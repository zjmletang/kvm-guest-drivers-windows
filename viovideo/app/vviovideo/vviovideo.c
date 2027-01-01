/*
 * Copyright (c) 2026  Red Hat, Inc.
 * Copyright (c) 2026 Alibaba Cloud Computing Ltd.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met :
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and / or other materials provided with the distribution.
 * 3. Neither the names of the copyright holders nor the names of their contributors
 *    may be used to endorse or promote products derived from this software
 *    without specific prior written permission.
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS ``AS IS'' AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED.IN NO EVENT SHALL THE COPYRIGHT HOLDERS OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS
 * OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY
 * OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
 * SUCH DAMAGE.
 */

/*
 * User space helper library for the viovideo driver. The driver exposes one
 * IOCTL per virtio-video command; this layer adds the buffer pools, the
 * output thread and the decoder resolution change handling an application
 * should not have to care about.
 */
#include <windows.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <setupapi.h>

#include "vviovideo.h"
#include "..\..\sys\public.h"
#include "..\..\sys\viovideo.h"

#define VV_BUFFER_COUNT     4
#define VV_QUEUE_RESP_SIZE  sizeof(struct virtio_video_resource_queue_resp)

#define VV_DEFAULT_WIDTH    640
#define VV_DEFAULT_HEIGHT   480

#define VV_MAX_QUEUED_BYTES (128u * 1024u * 1024u)
#define VV_INPUT_TIMEOUT    15000

struct VV_DEVICE
{
    HANDLE handle;
    BOOL encoder;
    unsigned int command_queue_size; /* descriptors of the command virtqueue, 0 when unknown */
};

typedef struct _VV_QUEUED_FRAME
{
    struct _VV_QUEUED_FRAME *next;
    size_t size;
    unsigned int flags;
    BYTE data[1];
} VV_QUEUED_FRAME;

/* Bound the memory held for a slow consumer. */
typedef struct _VV_OUTPUT_QUEUE
{
    CRITICAL_SECTION lock;
    HANDLE event; /* signaled when a frame is queued or the state changes */
    VV_QUEUED_FRAME *head;
    VV_QUEUED_FRAME *tail;
    size_t queued_bytes;
    volatile LONG eos; /* the device returned the end of the stream */
    volatile LONG failed;
    DWORD error; /* GetLastError() of the failed OUTPUT queue request */
} VV_OUTPUT_QUEUE;

/* A bitstream chunk waiting for the device to return its input buffer */
typedef struct _VV_INPUT_REQUEST
{
    OVERLAPPED overlapped;
    HANDLE event;
    BYTE *buffer; /* VIOVIDEO_RESOURCE_QUEUE_INPUT followed by the data, alive until completion */
    struct virtio_video_resource_queue_resp resp;
    DWORD returned;
} VV_INPUT_REQUEST;

struct VV_STREAM
{
    VV_DEVICE *device;
    unsigned int stream_id;
    unsigned int coded_format;
    unsigned int raw_format;
    unsigned int width;
    unsigned int height;

    size_t input_buffer_size;
    unsigned int input_resources[VV_BUFFER_COUNT];
    unsigned int input_count;
    unsigned int input_limit; /* input chunks in flight, keeps a command chain for the OUTPUT queue */
    unsigned int input_sequence[VV_BUFFER_COUNT];
    VV_INPUT_REQUEST *input_pending[VV_BUFFER_COUNT]; /* index = input resource slot */

    BOOL encoderFailed;
    BYTE *encoded; /* queue reply and the following compressed frame */
    size_t frame_size;
    unsigned int output_resources[VV_BUFFER_COUNT];
    unsigned int output_count;

    VV_OUTPUT_QUEUE output;
    HANDLE output_thread;
    volatile LONG output_stop;

    int resolution_known; /* the decoder reported the frame size */
    unsigned int submitted;
    unsigned int input_errors;
};

/* Cancellation is asynchronous. Keep the request storage until completion. */
static void vv_cancel_io(HANDLE handle, OVERLAPPED *overlapped)
{
    DWORD bytes;

    CancelIoEx(handle, overlapped);
    GetOverlappedResult(handle, overlapped, &bytes, TRUE);
}

/* DeviceIoControl wrapper: every request waits for its own completion so that the
 * pending OUTPUT queue requests of the output thread do not block the caller */
static BOOL vv_ioctl(HANDLE handle,
                     ULONG code,
                     const void *input,
                     DWORD inputLength,
                     void *output,
                     DWORD outputLength,
                     DWORD *returned,
                     DWORD timeoutMs)
{
    OVERLAPPED overlapped;
    DWORD bytes = 0;
    BOOL ok;

    ZeroMemory(&overlapped, sizeof(overlapped));
    overlapped.hEvent = CreateEvent(NULL, TRUE, FALSE, NULL);
    if (overlapped.hEvent == NULL)
    {
        return FALSE;
    }
    ok = DeviceIoControl(handle, code, (LPVOID)input, inputLength, output, outputLength, &bytes, &overlapped);
    if (!ok)
    {
        if (GetLastError() != ERROR_IO_PENDING)
        {
            DWORD error = GetLastError();
            CloseHandle(overlapped.hEvent);
            SetLastError(error);
            return FALSE;
        }
        if (WaitForSingleObject(overlapped.hEvent, timeoutMs) != WAIT_OBJECT_0)
        {
            vv_cancel_io(handle, &overlapped);
            CloseHandle(overlapped.hEvent);
            SetLastError(WAIT_TIMEOUT);
            return FALSE;
        }
        ok = GetOverlappedResult(handle, &overlapped, &bytes, FALSE);
    }
    if (!ok)
    {
        DWORD error = GetLastError();
        CloseHandle(overlapped.hEvent);
        SetLastError(error);
        return FALSE;
    }
    CloseHandle(overlapped.hEvent);
    if (returned != NULL)
    {
        *returned = bytes;
    }
    return ok;
}

/* Finds the device interface of the first viovideo device */
static HANDLE vv_open_device(const GUID *guid)
{
    HDEVINFO devices;
    SP_DEVICE_INTERFACE_DATA interfaceData;
    PSP_DEVICE_INTERFACE_DETAIL_DATA detail;
    DWORD required = 0;
    HANDLE handle = INVALID_HANDLE_VALUE;

    devices = SetupDiGetClassDevs(guid, NULL, NULL, DIGCF_PRESENT | DIGCF_DEVICEINTERFACE);
    if (devices == INVALID_HANDLE_VALUE)
    {
        return handle;
    }
    ZeroMemory(&interfaceData, sizeof(interfaceData));
    interfaceData.cbSize = sizeof(interfaceData);
    if (SetupDiEnumDeviceInterfaces(devices, NULL, guid, 0, &interfaceData) &&
        !SetupDiGetDeviceInterfaceDetail(devices, &interfaceData, NULL, 0, &required, NULL) &&
        GetLastError() == ERROR_INSUFFICIENT_BUFFER && required >= sizeof(*detail))
    {
        detail = (PSP_DEVICE_INTERFACE_DETAIL_DATA)malloc(required);
        if (detail != NULL)
        {
            detail->cbSize = sizeof(SP_DEVICE_INTERFACE_DETAIL_DATA);
            if (SetupDiGetDeviceInterfaceDetail(devices, &interfaceData, detail, required, NULL, NULL))
            {
                handle = CreateFile(detail->DevicePath,
                                    GENERIC_READ | GENERIC_WRITE,
                                    0,
                                    NULL,
                                    OPEN_EXISTING,
                                    FILE_FLAG_OVERLAPPED,
                                    NULL);
            }
            free(detail);
        }
    }
    SetupDiDestroyDeviceInfoList(devices);
    return handle;
}

static VV_DEVICE *vv_open_codec(BOOL encoder)
{
    VV_DEVICE *device;
    VV_DEVICE_INFO info;
    HANDLE handle = vv_open_device(encoder ? &GUID_DEVINTERFACE_VIOVIDEO_ENCODER : &GUID_DEVINTERFACE_VIOVIDEO);

    if (handle == INVALID_HANDLE_VALUE)
    {
        return NULL;
    }
    device = (VV_DEVICE *)calloc(1, sizeof(*device));
    if (device == NULL)
    {
        CloseHandle(handle);
        return NULL;
    }
    device->handle = handle;
    device->encoder = encoder;
    if (vv_get_info(device, &info) == VV_OK)
    {
        device->command_queue_size = info.command_queue_size;
    }
    return device;
}

VV_DEVICE *vv_open(void)
{
    return vv_open_codec(FALSE);
}

VV_DEVICE *vv_open_encoder(void)
{
    return vv_open_codec(TRUE);
}

void vv_close(VV_DEVICE *device)
{
    if (device != NULL)
    {
        CloseHandle(device->handle);
        free(device);
    }
}

int vv_get_info(VV_DEVICE *device, VV_DEVICE_INFO *info)
{
    VIOVIDEO_DEVICE_INFO devInfo;

    if (device == NULL || info == NULL)
    {
        return VV_ERROR_INVALID;
    }
    if (!vv_ioctl(device->handle, IOCTL_VIOVIDEO_GET_INFO, NULL, 0, &devInfo, sizeof(devInfo), NULL, INFINITE))
    {
        return VV_ERROR;
    }
    info->version = devInfo.version;
    info->max_caps_length = devInfo.max_caps_length;
    info->max_resp_length = devInfo.max_resp_length;
    info->command_queue_size = devInfo.command_queue_size;
    return VV_OK;
}

static int vv_get_params(VV_STREAM *stream, ULONG queueType, struct virtio_video_params *params)
{
    VIOVIDEO_QUEUE_INPUT input;
    struct virtio_video_get_params_resp resp;
    DWORD bytes;

    ZeroMemory(&input, sizeof(input));
    input.stream_id = stream->stream_id;
    input.queue_type = queueType;
    if (!vv_ioctl(stream->device->handle,
                  IOCTL_VIOVIDEO_GET_PARAMS,
                  &input,
                  sizeof(input),
                  &resp,
                  sizeof(resp),
                  &bytes,
                  INFINITE))
    {
        return VV_ERROR;
    }
    if (bytes != sizeof(resp) || resp.hdr.type != VIRTIO_VIDEO_RESP_OK_GET_PARAMS ||
        (resp.hdr.stream_id != 0 && resp.hdr.stream_id != stream->stream_id) || resp.params.queue_type != queueType)
    {
        return VV_ERROR_DEVICE;
    }
    *params = resp.params;
    return VV_OK;
}

static int vv_set_params(VV_STREAM *stream, struct virtio_video_params *params)
{
    VIOVIDEO_SET_PARAMS_INPUT input;
    struct virtio_video_cmd_hdr resp;

    ZeroMemory(&input, sizeof(input));
    input.stream_id = stream->stream_id;
    input.params = *params;
    if (!vv_ioctl(stream->device->handle,
                  IOCTL_VIOVIDEO_SET_PARAMS,
                  &input,
                  sizeof(input),
                  &resp,
                  sizeof(resp),
                  NULL,
                  INFINITE))
    {
        return (GetLastError() == ERROR_INSUFFICIENT_BUFFER || GetLastError() == ERROR_INVALID_PARAMETER) ? VV_ERROR_DEVICE
                                                                                                          : VV_ERROR;
    }
    return VV_OK;
}

static int vv_create_resource(VV_STREAM *stream, ULONG queueType, size_t size, unsigned int *resourceId)
{
    VIOVIDEO_RESOURCE_CREATE_INPUT input;

    ZeroMemory(&input, sizeof(input));
    input.stream_id = stream->stream_id;
    input.queue_type = queueType;
    input.num_planes = 1;
    input.plane_sizes[0] = (ULONG)size;
    if (!vv_ioctl(stream->device->handle,
                  IOCTL_VIOVIDEO_RESOURCE_CREATE,
                  &input,
                  sizeof(input),
                  resourceId,
                  sizeof(*resourceId),
                  NULL,
                  INFINITE))
    {
        return (GetLastError() == ERROR_WORKING_SET_QUOTA || GetLastError() == ERROR_NOT_ENOUGH_MEMORY) ? VV_ERROR_DEVICE
                                                                                                        : VV_ERROR;
    }
    return VV_OK;
}

static int vv_destroy_resources(VV_STREAM *stream, ULONG queueType)
{
    VIOVIDEO_QUEUE_INPUT input;
    struct virtio_video_cmd_hdr resp;

    ZeroMemory(&input, sizeof(input));
    input.stream_id = stream->stream_id;
    input.queue_type = queueType;
    if (!vv_ioctl(stream->device->handle,
                  IOCTL_VIOVIDEO_RESOURCE_DESTROY_ALL,
                  &input,
                  sizeof(input),
                  &resp,
                  sizeof(resp),
                  NULL,
                  INFINITE))
    {
        return VV_ERROR;
    }
    return VV_OK;
}

static int vv_queue_clear(VV_STREAM *stream, ULONG queueType)
{
    VIOVIDEO_QUEUE_INPUT input;
    struct virtio_video_resource_queue_resp resp;

    ZeroMemory(&input, sizeof(input));
    input.stream_id = stream->stream_id;
    input.queue_type = queueType;
    if (!vv_ioctl(stream->device->handle,
                  IOCTL_VIOVIDEO_QUEUE_CLEAR,
                  &input,
                  sizeof(input),
                  &resp,
                  sizeof(resp),
                  NULL,
                  INFINITE))
    {
        return VV_ERROR;
    }
    return VV_OK;
}

static int vv_wait_event(VV_STREAM *stream, struct virtio_video_event *event, DWORD timeoutMs)
{
    if (!vv_ioctl(stream->device->handle, IOCTL_VIOVIDEO_GET_EVENT, NULL, 0, event, sizeof(*event), NULL, timeoutMs))
    {
        return (GetLastError() == WAIT_TIMEOUT) ? VV_ERROR_TIMEOUT : VV_ERROR;
    }
    return VV_OK;
}

static void vv_output_push(VV_STREAM *stream, size_t size, unsigned int flags, const void *data)
{
    VV_OUTPUT_QUEUE *queue = &stream->output;
    VV_QUEUED_FRAME *frame;

    if (size == 0)
    {
        return;
    }
    EnterCriticalSection(&queue->lock);
    if (size > VV_MAX_QUEUED_BYTES - queue->queued_bytes)
    {
        queue->error = ERROR_NOT_ENOUGH_MEMORY;
        InterlockedExchange(&queue->failed, 1);
        LeaveCriticalSection(&queue->lock);
        SetEvent(queue->event);
        return;
    }
    LeaveCriticalSection(&queue->lock);
    frame = (VV_QUEUED_FRAME *)malloc(FIELD_OFFSET(VV_QUEUED_FRAME, data) + size);
    if (frame == NULL)
    {
        queue->error = ERROR_NOT_ENOUGH_MEMORY;
        InterlockedExchange(&queue->failed, 1);
        SetEvent(queue->event);
        return;
    }
    frame->size = size;
    frame->flags = flags;
    memcpy(frame->data, data, size);

    EnterCriticalSection(&queue->lock);
    frame->next = NULL;
    if (queue->tail != NULL)
    {
        queue->tail->next = frame;
    }
    else
    {
        queue->head = frame;
    }
    queue->tail = frame;
    queue->queued_bytes += size;
    LeaveCriticalSection(&queue->lock);
    SetEvent(queue->event);
}

/* Drops the frames waiting for the application */
static void vv_output_clear(VV_STREAM *stream)
{
    VV_OUTPUT_QUEUE *queue = &stream->output;
    VV_QUEUED_FRAME *frame;

    EnterCriticalSection(&queue->lock);
    while (queue->head != NULL)
    {
        frame = queue->head;
        queue->head = frame->next;
        free(frame);
    }
    queue->tail = NULL;
    queue->queued_bytes = 0;
    LeaveCriticalSection(&queue->lock);
}

/* Queues the OUTPUT buffers round robin and moves the decoded frames to the queue */
static DWORD WINAPI vv_output_thread(LPVOID arg)
{
    VV_STREAM *stream = (VV_STREAM *)arg;
    BYTE *buffer = (BYTE *)malloc(VV_QUEUE_RESP_SIZE + stream->frame_size);
    unsigned int i;

    if (buffer == NULL)
    {
        InterlockedExchange(&stream->output.failed, 1);
        SetEvent(stream->output.event);
        return 1;
    }

    for (i = 0; !stream->output.failed && !stream->output_stop; i = (i + 1) % stream->output_count)
    {
        VIOVIDEO_RESOURCE_QUEUE_INPUT input;
        struct virtio_video_resource_queue_resp *resp = (struct virtio_video_resource_queue_resp *)buffer;
        DWORD returned = 0;

        ZeroMemory(&input, sizeof(input));
        input.stream_id = stream->stream_id;
        input.queue_type = VIRTIO_VIDEO_QUEUE_TYPE_OUTPUT;
        input.resource_id = stream->output_resources[i];
        input.num_data_sizes = 1;
        input.data_sizes[0] = 0; /* no data to process, the device fills the buffer */
        input.data_bytes = (ULONG)stream->frame_size;
        ZeroMemory(buffer, VV_QUEUE_RESP_SIZE + stream->frame_size);
        if (!vv_ioctl(stream->device->handle,
                      IOCTL_VIOVIDEO_RESOURCE_QUEUE,
                      &input,
                      sizeof(input),
                      buffer,
                      (DWORD)(VV_QUEUE_RESP_SIZE + stream->frame_size),
                      &returned,
                      INFINITE))
        {
            if (stream->output_stop)
            {
                /* The QUEUE_CLEAR issued on stop completes the pending request with an error */
                break;
            }
            stream->output.error = GetLastError();
            InterlockedExchange(&stream->output.failed, 1);
            SetEvent(stream->output.event);
            break;
        }
        if (resp->flags & VIRTIO_VIDEO_BUFFER_FLAG_ERR)
        {
            stream->output.error = ERROR_INVALID_DATA;
            InterlockedExchange(&stream->output.failed, 1);
            break;
        }
        if (resp->flags & VIRTIO_VIDEO_BUFFER_FLAG_EOS)
        {
            EnterCriticalSection(&stream->output.lock);
            stream->output.eos = 1;
            LeaveCriticalSection(&stream->output.lock);
            SetEvent(stream->output.event);
            break;
        }
        if (returned > VV_QUEUE_RESP_SIZE)
        {
            vv_output_push(stream, returned - VV_QUEUE_RESP_SIZE, resp->flags, buffer + VV_QUEUE_RESP_SIZE);
        }
    }
    free(buffer);
    SetEvent(stream->output.event);
    return 0;
}

static int vv_start_outputs(VV_STREAM *stream)
{
    stream->output_stop = 0;
    ResetEvent(stream->output.event);
    stream->output_thread = CreateThread(NULL, 0, vv_output_thread, stream, 0, NULL);
    return (stream->output_thread != NULL) ? VV_OK : VV_ERROR;
}

static void vv_stop_outputs(VV_STREAM *stream)
{
    HANDLE thread = stream->output_thread;

    if (thread == NULL)
    {
        return;
    }
    stream->output_thread = NULL;
    InterlockedExchange(&stream->output_stop, 1);
    /* Returns the request the thread is waiting on */
    vv_queue_clear(stream, VIRTIO_VIDEO_QUEUE_TYPE_OUTPUT);
    if (WaitForSingleObject(thread, 15000) != WAIT_OBJECT_0)
    {
        CancelIoEx(stream->device->handle, NULL);
        WaitForSingleObject(thread, INFINITE);
    }
    CloseHandle(thread);
}

/* A format change can take effect before a later parameter is rejected.
 * On invalid parameter, accept only a verified change of pixel format
 * that leaves the existing single-plane buffer geometry intact. */
static int vv_set_capture_format(VV_STREAM *stream, struct virtio_video_params *params)
{
    struct virtio_video_params request = {0};
    struct virtio_video_params actual;
    int rc;
    BOOL rejected;

    /* STREAM_CREATE fixes the memory type for both queues. Only carry
     * the negotiated dimensions and crop into this format request. */
    request.queue_type = VIRTIO_VIDEO_QUEUE_TYPE_OUTPUT;
    request.frame_width = params->frame_width;
    request.frame_height = params->frame_height;
    request.crop = params->crop;
    request.format = stream->raw_format;
    request.num_planes = 1;
    request.resource_type = VIRTIO_VIDEO_MEM_TYPE_GUEST_PAGES;
    rc = vv_set_params(stream, &request);
    rejected = rc == VV_ERROR_DEVICE && GetLastError() == ERROR_INVALID_PARAMETER;
    if (rc != VV_OK && !rejected)
    {
        return rc;
    }
    rc = vv_get_params(stream, VIRTIO_VIDEO_QUEUE_TYPE_OUTPUT, &actual);
    if (rc != VV_OK)
    {
        return rc;
    }
    if (actual.format != request.format || actual.num_planes != 1)
    {
        return VV_ERROR_DEVICE;
    }
    if (rejected &&
        (params->num_planes != 1 || params->format == request.format || actual.frame_width != params->frame_width ||
         actual.frame_height != params->frame_height || memcmp(&actual.crop, &params->crop, sizeof(actual.crop)) != 0 ||
         actual.plane_formats[0].stride != params->plane_formats[0].stride ||
         actual.plane_formats[0].plane_size != params->plane_formats[0].plane_size))
    {
        return VV_ERROR_DEVICE;
    }
    *params = actual;
    return VV_OK;
}

/* Creates the OUTPUT buffers for the frame size the decoder reported */
static int vv_create_outputs(VV_STREAM *stream)
{
    struct virtio_video_params params;
    unsigned int i;
    int rc;

    rc = vv_get_params(stream, VIRTIO_VIDEO_QUEUE_TYPE_OUTPUT, &params);
    if (rc != VV_OK)
    {
        return rc;
    }
    /* Keep the decoder's negotiated dimensions and stride, including padding. */
    if (params.format != stream->raw_format || params.num_planes != 1)
    {
        rc = vv_set_capture_format(stream, &params);
        if (rc != VV_OK)
        {
            return rc;
        }
    }
    if (params.frame_width == 0 || params.frame_height == 0 || params.plane_formats[0].plane_size == 0 ||
        params.plane_formats[0].plane_size > VV_MAX_QUEUED_BYTES)
    {
        return VV_ERROR_DEVICE;
    }
    stream->frame_size = params.plane_formats[0].plane_size;
    for (i = 0; i < VV_BUFFER_COUNT; i++)
    {
        rc = vv_create_resource(stream,
                                VIRTIO_VIDEO_QUEUE_TYPE_OUTPUT,
                                stream->frame_size,
                                &stream->output_resources[i]);
        if (rc != VV_OK)
        {
            stream->output_count = i;
            return rc;
        }
    }
    stream->output_count = VV_BUFFER_COUNT;
    return VV_OK;
}

static void vv_destroy_outputs(VV_STREAM *stream)
{
    vv_destroy_resources(stream, VIRTIO_VIDEO_QUEUE_TYPE_OUTPUT);
    stream->output_count = 0;
}

static int vv_create_stream(VV_DEVICE *device,
                            unsigned int coded,
                            unsigned int raw,
                            unsigned int width,
                            unsigned int height,
                            VV_STREAM **out)
{
    VV_STREAM *stream;
    VIOVIDEO_STREAM_CREATE_INPUT create;
    int rc;

    if (device == NULL || out == NULL)
    {
        return VV_ERROR_INVALID;
    }
    *out = NULL;
    stream = (VV_STREAM *)calloc(1, sizeof(*stream));
    if (stream == NULL)
    {
        return VV_ERROR;
    }
    stream->device = device;
    stream->coded_format = coded;
    stream->raw_format = raw;
    stream->width = width;
    stream->height = height;
    InitializeCriticalSection(&stream->output.lock);
    stream->output.event = CreateEvent(NULL, TRUE, FALSE, NULL);
    if (stream->output.event == NULL)
    {
        rc = VV_ERROR;
        goto Fail;
    }
    if (!width || !height || stream->width > 16384 || stream->height > 16384 || device->command_queue_size < 6)
    {
        rc = VV_ERROR_INVALID;
        goto Fail;
    }

    ZeroMemory(&create, sizeof(create));
    create.coded_format = stream->coded_format;
    strcpy_s(create.tag, sizeof(create.tag), "vviovideo");
    if (!vv_ioctl(device->handle,
                  IOCTL_VIOVIDEO_STREAM_CREATE,
                  &create,
                  sizeof(create),
                  &stream->stream_id,
                  sizeof(stream->stream_id),
                  NULL,
                  INFINITE))
    {
        rc = VV_ERROR;
        goto Fail;
    }

    *out = stream;
    return VV_OK;

Fail:
    if (stream->output.event != NULL)
    {
        CloseHandle(stream->output.event);
    }
    DeleteCriticalSection(&stream->output.lock);
    free(stream);
    return rc;
}

static void vv_release_stream(VV_STREAM *stream)
{
    VIOVIDEO_STREAM_INPUT input = {0};
    struct virtio_video_cmd_hdr resp;
    input.stream_id = stream->stream_id;
    vv_ioctl(stream->device->handle,
             IOCTL_VIOVIDEO_STREAM_DESTROY,
             &input,
             sizeof(input),
             &resp,
             sizeof(resp),
             NULL,
             INFINITE);
    vv_output_clear(stream);
    CloseHandle(stream->output.event);
    DeleteCriticalSection(&stream->output.lock);
    free(stream->encoded);
    free(stream);
}

int vv_create_decoder(VV_DEVICE *device, const VV_DECODER_PARAMS *params, VV_STREAM **out)
{
    VV_DECODER_PARAMS defaults;
    VV_STREAM *stream;
    struct virtio_video_params vparams;
    unsigned int i;
    int rc;

    if (device == NULL || device->encoder || out == NULL)
    {
        return VV_ERROR_INVALID;
    }
    *out = NULL;
    ZeroMemory(&defaults, sizeof(defaults));
    if (params == NULL)
    {
        params = &defaults;
    }
    rc = vv_create_stream(device,
                          params->coded_format ? params->coded_format : VIRTIO_VIDEO_FORMAT_FWHT,
                          params->raw_format ? params->raw_format : VIRTIO_VIDEO_FORMAT_YUV420,
                          params->width ? params->width : VV_DEFAULT_WIDTH,
                          params->height ? params->height : VV_DEFAULT_HEIGHT,
                          &stream);
    if (rc != VV_OK)
    {
        return rc;
    }
    /* INPUT queue: the bitstream */
    ZeroMemory(&vparams, sizeof(vparams));
    vparams.queue_type = VIRTIO_VIDEO_QUEUE_TYPE_INPUT;
    vparams.format = stream->coded_format;
    vparams.frame_width = stream->width;
    vparams.frame_height = stream->height;
    vparams.num_planes = 1;
    vparams.resource_type = VIRTIO_VIDEO_MEM_TYPE_GUEST_PAGES;
    rc = vv_set_params(stream, &vparams);
    if (rc != VV_OK)
    {
        goto DestroyStream;
    }
    rc = vv_get_params(stream, VIRTIO_VIDEO_QUEUE_TYPE_INPUT, &vparams);
    if (rc != VV_OK)
    {
        goto DestroyStream;
    }
    if (vparams.format != stream->coded_format || vparams.num_planes != 1 || vparams.plane_formats[0].plane_size == 0)
    {
        rc = VV_ERROR_DEVICE;
        goto DestroyStream;
    }
    stream->input_buffer_size = vparams.plane_formats[0].plane_size;
    for (i = 0; i < VV_BUFFER_COUNT; i++)
    {
        rc = vv_create_resource(stream,
                                VIRTIO_VIDEO_QUEUE_TYPE_INPUT,
                                stream->input_buffer_size,
                                &stream->input_resources[i]);
        if (rc != VV_OK)
        {
            goto DestroyInputs;
        }
        stream->input_count++;
    }
    /* Two descriptors per buffer. Leave one chain each for capture and control. */
    stream->input_limit = min(VV_BUFFER_COUNT, device->command_queue_size / 2 - 2);

    /* Allocate capture buffers once the first input reveals the frame size. */
    *out = stream;
    return VV_OK;

DestroyInputs:
    vv_destroy_resources(stream, VIRTIO_VIDEO_QUEUE_TYPE_INPUT);
DestroyStream:
    vv_release_stream(stream);
    return rc;
}

static void vv_free_input(VV_INPUT_REQUEST *pending)
{
    if (pending->event != NULL)
    {
        CloseHandle(pending->event);
    }
    free(pending->buffer);
    free(pending);
}

void vv_destroy(VV_STREAM *stream)
{
    unsigned int i;

    if (stream == NULL)
    {
        return;
    }
    vv_stop_outputs(stream);
    if (stream->device->encoder)
    {
        vv_queue_clear(stream, VIRTIO_VIDEO_QUEUE_TYPE_OUTPUT);
    }
    /* Let the device return the bitstream chunks it still holds: a cancelled
     * request would leave its descriptors in the virtqueue for good */
    vv_queue_clear(stream, VIRTIO_VIDEO_QUEUE_TYPE_INPUT);
    for (i = 0; i < VV_BUFFER_COUNT; i++)
    {
        VV_INPUT_REQUEST *pending = stream->input_pending[i];
        if (pending != NULL)
        {
            vv_cancel_io(stream->device->handle, &pending->overlapped);
            vv_free_input(pending);
        }
    }
    vv_destroy_outputs(stream);
    vv_destroy_resources(stream, VIRTIO_VIDEO_QUEUE_TYPE_INPUT);
    vv_release_stream(stream);
}

size_t vv_get_input_buffer_size(VV_STREAM *stream)
{
    return stream->input_buffer_size;
}

/* Wait for the initial capture format before posting any OUTPUT buffers. */
static int vv_setup_capture(VV_STREAM *stream)
{
    struct virtio_video_event event;
    int rc = vv_wait_event(stream, &event, VV_INPUT_TIMEOUT);

    if (rc != VV_OK)
    {
        return rc;
    }
    if (event.event_type != VIRTIO_VIDEO_EVENT_DECODER_RESOLUTION_CHANGED || event.stream_id != stream->stream_id)
    {
        return VV_ERROR_STREAM;
    }
    rc = vv_create_outputs(stream);
    return (rc == VV_OK) ? vv_start_outputs(stream) : rc;
}

/* Wait for completion and check the status of the input buffer.
 * Aborts when the OUTPUT side failed: without capture buffers the device
 * never returns the bitstream. */
static int vv_input_wait(VV_STREAM *stream, unsigned int slot, DWORD timeoutMs)
{
    VV_INPUT_REQUEST *pending = stream->input_pending[slot];
    DWORD bytes = 0, waited = 0;

    if (pending == NULL)
    {
        return VV_OK;
    }
    while (WaitForSingleObject(pending->event, 100) != WAIT_OBJECT_0)
    {
        waited += 100;
        if (stream->output.failed)
        {
            return VV_ERROR_STREAM;
        }
        if (timeoutMs != INFINITE && waited >= timeoutMs)
        {
            return VV_ERROR_TIMEOUT;
        }
    }
    if (!GetOverlappedResult(stream->device->handle, &pending->overlapped, &bytes, FALSE) ||
        bytes != sizeof(pending->resp))
    {
        bytes = 0;
    }
    /* A returned bitstream buffer may have a decoding error even when
     * the stream can still produce frames. Report it separately from
     * transport failures and errors on the capture queue. */
    if (bytes && (pending->resp.flags & VIRTIO_VIDEO_BUFFER_FLAG_ERR))
    {
        stream->input_errors++;
    }
    stream->input_pending[slot] = NULL;
    vv_free_input(pending);
    return bytes ? VV_OK : VV_ERROR;
}

/* Queues a bitstream chunk without waiting for the device: the device only
 * returns an input buffer after the decoder consumed it, which for a multi
 * frame chunk requires the application to keep taking frames meanwhile. */
static int vv_input_queue(VV_STREAM *stream, const void *data, size_t size, unsigned int slot)
{
    VV_INPUT_REQUEST *pending;
    VIOVIDEO_RESOURCE_QUEUE_INPUT *input;

    pending = (VV_INPUT_REQUEST *)calloc(1, sizeof(*pending));
    if (pending == NULL)
    {
        return VV_ERROR;
    }
    pending->event = CreateEvent(NULL, TRUE, FALSE, NULL);
    pending->buffer = (BYTE *)malloc(sizeof(*input) + size);
    if (pending->event == NULL || pending->buffer == NULL)
    {
        vv_free_input(pending);
        return VV_ERROR;
    }
    pending->overlapped.hEvent = pending->event;
    input = (VIOVIDEO_RESOURCE_QUEUE_INPUT *)pending->buffer;
    ZeroMemory(input, sizeof(*input));
    input->stream_id = stream->stream_id;
    input->queue_type = VIRTIO_VIDEO_QUEUE_TYPE_INPUT;
    input->resource_id = stream->input_resources[slot];
    input->num_data_sizes = 1;
    input->data_sizes[0] = (ULONG)size;
    input->data_bytes = (ULONG)size;
    memcpy(pending->buffer + sizeof(*input), data, size);
    stream->input_pending[slot] = pending;
    stream->input_sequence[slot] = stream->submitted;
    if (!DeviceIoControl(stream->device->handle,
                         IOCTL_VIOVIDEO_RESOURCE_QUEUE,
                         pending->buffer,
                         (DWORD)(sizeof(*input) + size),
                         &pending->resp,
                         sizeof(pending->resp),
                         &pending->returned,
                         &pending->overlapped) &&
        GetLastError() != ERROR_IO_PENDING)
    {
        stream->input_pending[slot] = NULL;
        vv_free_input(pending);
        return VV_ERROR;
    }
    return VV_OK;
}

/* Waits for the oldest pending chunk once input_limit chunks are in flight */
static int vv_input_wait_oldest(VV_STREAM *stream)
{
    unsigned int i, oldest = VV_BUFFER_COUNT;
    int rc;

    for (i = 0; i < VV_BUFFER_COUNT; i++)
    {
        if (stream->input_pending[i] != NULL &&
            (oldest == VV_BUFFER_COUNT || stream->input_sequence[i] < stream->input_sequence[oldest]))
        {
            oldest = i;
        }
    }
    if (oldest == VV_BUFFER_COUNT)
    {
        return VV_OK;
    }
    rc = vv_input_wait(stream, oldest, VV_INPUT_TIMEOUT);
    return rc;
}

int vv_submit(VV_STREAM *stream, const void *data, size_t size)
{
    unsigned int pending = 0, i, slot;
    int rc;

    if (stream == NULL || stream->device->encoder || data == NULL)
    {
        return VV_ERROR_INVALID;
    }
    if (size == 0 || size > stream->input_buffer_size)
    {
        return VV_ERROR_TOO_LARGE;
    }
    for (i = 0; i < VV_BUFFER_COUNT; i++)
    {
        if (stream->input_pending[i] != NULL)
        {
            pending++;
        }
    }
    if (pending >= stream->input_limit)
    {
        rc = vv_input_wait_oldest(stream);
        if (rc != VV_OK)
        {
            return rc;
        }
    }
    /* Up to input_limit chunks may be in flight */
    slot = stream->submitted % stream->input_count;
    rc = vv_input_wait(stream, slot, VV_INPUT_TIMEOUT);
    if (rc != VV_OK)
    {
        return rc;
    }
    rc = vv_input_queue(stream, data, size, slot);
    if (rc != VV_OK)
    {
        return rc;
    }
    stream->submitted++;

    if (!stream->resolution_known)
    {
        rc = vv_setup_capture(stream);
        if (rc != VV_OK)
        {
            return rc;
        }
        stream->resolution_known = 1;
    }
    return VV_OK;
}

int vv_get_frame(VV_STREAM *stream, VV_FRAME *frame, int timeout_ms)
{
    VV_OUTPUT_QUEUE *queue;
    VV_QUEUED_FRAME *queued = NULL;
    DWORD wait;

    if (stream == NULL || stream->device->encoder || frame == NULL || frame->data == NULL)
    {
        return VV_ERROR_INVALID;
    }
    queue = &stream->output;
    for (;;)
    {
        EnterCriticalSection(&queue->lock);
        if (queue->head != NULL)
        {
            if (queue->head->size > frame->capacity)
            {
                frame->size = queue->head->size;
                LeaveCriticalSection(&queue->lock);
                return VV_ERROR_TOO_LARGE;
            }
            queued = queue->head;
            queue->queued_bytes -= queued->size;
            queue->head = queued->next;
            if (queue->head == NULL)
            {
                queue->tail = NULL;
            }
        }
        else if (queue->eos || queue->failed)
        {
            /* Check the empty queue and terminal state under the same lock.
             * A final frame can arrive immediately before EOS. */
            int rc = queue->eos ? 1 : VV_ERROR_STREAM;
            LeaveCriticalSection(&queue->lock);
            return rc;
        }
        LeaveCriticalSection(&queue->lock);
        if (queued != NULL)
        {
            frame->size = queued->size;
            frame->flags = queued->flags;
            memcpy(frame->data, queued->data, frame->size);
            free(queued);
            return VV_OK;
        }
        /* Pump the event before waiting, the queue may have been filled meanwhile */
        ResetEvent(queue->event);
        EnterCriticalSection(&queue->lock);
        if (queue->head != NULL || queue->eos || queue->failed)
        {
            LeaveCriticalSection(&queue->lock);
            continue;
        }
        LeaveCriticalSection(&queue->lock);
        wait = WaitForSingleObject(queue->event, timeout_ms < 0 ? INFINITE : (DWORD)timeout_ms);
        if (wait != WAIT_OBJECT_0)
        {
            return VV_ERROR_TIMEOUT;
        }
    }
}

int vv_drain(VV_STREAM *stream)
{
    VIOVIDEO_STREAM_INPUT input;
    struct virtio_video_resource_queue_resp resp;
    unsigned int i;
    int rc;

    if (stream == NULL || stream->device->encoder)
    {
        return VV_ERROR_INVALID;
    }
    /* The device must have consumed every bitstream chunk before the drain */
    for (i = 0; i < VV_BUFFER_COUNT; i++)
    {
        rc = vv_input_wait(stream, i, VV_INPUT_TIMEOUT);
        if (rc != VV_OK)
        {
            return rc;
        }
    }
    ZeroMemory(&input, sizeof(input));
    input.stream_id = stream->stream_id;
    if (!vv_ioctl(stream->device->handle,
                  IOCTL_VIOVIDEO_STREAM_DRAIN,
                  &input,
                  sizeof(input),
                  &resp,
                  sizeof(resp),
                  NULL,
                  INFINITE))
    {
        return VV_ERROR;
    }
    return VV_OK;
}

DWORD vv_get_stream_error(VV_STREAM *stream)
{
    return (stream == NULL) ? ERROR_INVALID_HANDLE : stream->output.error;
}

unsigned int vv_get_input_errors(const VV_STREAM *stream)
{
    return stream->input_errors;
}

#define VV_FWHT_HEADER 44u

static unsigned int vv_be32(const BYTE *p)
{
    return ((unsigned int)p[0] << 24) | ((unsigned int)p[1] << 16) | ((unsigned int)p[2] << 8) | p[3];
}

/* A stateful FWHT v3 packet contains one coded picture and its header. */
static size_t vv_fwht_size(const BYTE *p,
                           size_t available,
                           unsigned int reported,
                           unsigned int width,
                           unsigned int height)
{
    unsigned int payload;
    if (available < VV_FWHT_HEADER || vv_be32(p) != 0x4f4f4f4f || vv_be32(p + 4) != 0xffffffff || vv_be32(p + 8) != 3 ||
        vv_be32(p + 12) != width || vv_be32(p + 16) != height)
    {
        return 0;
    }
    payload = vv_be32(p + 40);
    /* A multiplanar device may leave the top-level bytesused at zero.
     * Use the in-band length only for a validated FWHT v3 picture. */
    if (!payload || payload > available - VV_FWHT_HEADER || (reported && reported != payload + VV_FWHT_HEADER))
    {
        return 0;
    }
    return VV_FWHT_HEADER + payload;
}

static int vv_encoder_capacity(VV_STREAM *stream)
{
    struct virtio_video_params p;
    int rc = vv_get_params(stream, VIRTIO_VIDEO_QUEUE_TYPE_OUTPUT, &p);
    if (rc == VV_ERROR && GetLastError() == ERROR_INVALID_PARAMETER)
    {
        /* The reference device queries COMPOSE on coded capture queues.
         * vicodec rejects that query. Its FWHT allocation is bounded by
         * three bytes per pixel plus the frame header. The raw geometry
         * has already been checked against the negotiated input plane. */
        size_t bound = (size_t)stream->width * stream->height * 3 + VV_FWHT_HEADER;
        if (bound > VV_MAX_QUEUED_BYTES)
        {
            return VV_ERROR_TOO_LARGE;
        }
        stream->frame_size = bound;
        return VV_OK;
    }
    if (rc != VV_OK)
    {
        return rc;
    }
    if (p.format != stream->coded_format || p.num_planes != 1 || p.frame_width != stream->width ||
        p.frame_height != stream->height || p.plane_formats[0].plane_size <= VV_FWHT_HEADER ||
        p.plane_formats[0].plane_size > VV_MAX_QUEUED_BYTES)
    {
        return VV_ERROR_DEVICE;
    }
    stream->frame_size = p.plane_formats[0].plane_size;
    return VV_OK;
}

int vv_create_fwht_encoder(VV_DEVICE *device, unsigned int width, unsigned int height, VV_STREAM **out)
{
    VV_STREAM *stream;
    struct virtio_video_params p = {0};
    size_t size;
    int rc;

    if (!device || !device->encoder || !out || !width || !height || width > 16384 || height > 16384 || (width & 1) ||
        (height & 1))
    {
        return VV_ERROR_INVALID;
    }
    *out = NULL;
    size = (size_t)width * height * 3 / 2;
    if (size > VV_MAX_QUEUED_BYTES)
    {
        return VV_ERROR_TOO_LARGE;
    }
    rc = vv_create_stream(device, VIRTIO_VIDEO_FORMAT_FWHT, VIRTIO_VIDEO_FORMAT_YUV420, width, height, &stream);
    if (rc != VV_OK)
    {
        return rc;
    }
    p.queue_type = VIRTIO_VIDEO_QUEUE_TYPE_INPUT;
    p.format = stream->raw_format;
    p.frame_width = width;
    p.frame_height = height;
    p.num_planes = 1;
    p.resource_type = VIRTIO_VIDEO_MEM_TYPE_GUEST_PAGES;
    rc = vv_set_params(stream, &p);
    if (rc == VV_OK)
    {
        rc = vv_get_params(stream, VIRTIO_VIDEO_QUEUE_TYPE_INPUT, &p);
    }
    if (rc != VV_OK)
    {
        goto Fail;
    }
    if (p.format != stream->raw_format || p.num_planes != 1 || p.frame_width != width || p.frame_height != height ||
        p.plane_formats[0].stride != width || p.plane_formats[0].plane_size != size)
    {
        rc = VV_ERROR_DEVICE;
        goto Fail;
    }
    stream->input_buffer_size = size;
    rc = vv_encoder_capacity(stream);
    if (rc != VV_OK)
    {
        goto Fail;
    }
    stream->encoded = (BYTE *)malloc(VV_QUEUE_RESP_SIZE + stream->frame_size);
    if (!stream->encoded)
    {
        rc = VV_ERROR;
        goto Fail;
    }
    rc = vv_create_resource(stream, VIRTIO_VIDEO_QUEUE_TYPE_INPUT, size, &stream->input_resources[0]);
    if (rc != VV_OK)
    {
        goto Fail;
    }
    rc = vv_create_resource(stream, VIRTIO_VIDEO_QUEUE_TYPE_OUTPUT, stream->frame_size, &stream->output_resources[0]);
    if (rc != VV_OK)
    {
        vv_destroy_resources(stream, VIRTIO_VIDEO_QUEUE_TYPE_INPUT);
        goto Fail;
    }
    *out = stream;
    return VV_OK;
Fail:
    vv_release_stream(stream);
    return rc;
}

/* FWHT is synchronous at the picture boundary. Retire both buffers
 * before returning so the caller never has to drain delayed pictures. */
int vv_encode_fwht(VV_STREAM *stream, const void *data, size_t size, VV_FRAME *packet)
{
    VIOVIDEO_RESOURCE_QUEUE_INPUT q = {0};
    struct virtio_video_resource_queue_resp *resp;
    const BYTE *payload;
    DWORD bytes = 0;
    size_t length;
    int rc;

    if (!stream || !stream->encoded || !data || !packet || size != stream->input_buffer_size)
    {
        return VV_ERROR_INVALID;
    }
    packet->size = 0;
    packet->flags = 0;
    if (stream->encoderFailed)
    {
        return VV_ERROR_STREAM;
    }
    if (!packet->data || packet->capacity < stream->frame_size)
    {
        packet->size = stream->frame_size;
        return VV_ERROR_TOO_LARGE;
    }
    q.stream_id = stream->stream_id;
    q.queue_type = VIRTIO_VIDEO_QUEUE_TYPE_OUTPUT;
    q.resource_id = stream->output_resources[0];
    q.num_data_sizes = 1;
    q.data_bytes = (ULONG)stream->frame_size;
    rc = vv_input_queue(stream, data, size, 0);
    if (rc != VV_OK)
    {
        return rc;
    }
    stream->encoderFailed = TRUE;
    if (!vv_ioctl(stream->device->handle,
                  IOCTL_VIOVIDEO_RESOURCE_QUEUE,
                  &q,
                  sizeof(q),
                  stream->encoded,
                  (DWORD)(VV_QUEUE_RESP_SIZE + stream->frame_size),
                  &bytes,
                  VV_INPUT_TIMEOUT))
    {
        stream->output.error = GetLastError();
        return stream->output.error == WAIT_TIMEOUT ? VV_ERROR_TIMEOUT : VV_ERROR;
    }
    rc = vv_input_wait(stream, 0, VV_INPUT_TIMEOUT);
    if (rc != VV_OK)
    {
        return rc;
    }
    resp = (struct virtio_video_resource_queue_resp *)stream->encoded;
    if (stream->input_errors || bytes < VV_QUEUE_RESP_SIZE || bytes > VV_QUEUE_RESP_SIZE + stream->frame_size ||
        resp->hdr.type != VIRTIO_VIDEO_RESP_OK_RESOURCE_QUEUE || resp->hdr.stream_id != stream->stream_id ||
        (resp->flags & (VIRTIO_VIDEO_BUFFER_FLAG_ERR | VIRTIO_VIDEO_BUFFER_FLAG_EOS)))
    {
        return VV_ERROR_STREAM;
    }
    payload = stream->encoded + VV_QUEUE_RESP_SIZE;
    length = vv_fwht_size(payload, bytes - VV_QUEUE_RESP_SIZE, resp->size, stream->width, stream->height);
    if (!length)
    {
        return VV_ERROR_DEVICE;
    }
    memcpy(packet->data, payload, length);
    packet->size = length;
    packet->flags = resp->flags;
    stream->encoderFailed = FALSE;
    return VV_OK;
}
