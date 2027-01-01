/*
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

#include <windows.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <setupapi.h>

#include "vviovideo.h"
#include "..\..\sys\public.h"
#include "..\..\sys\viovideo.h"

#define VV_BUFFER_COUNT   4

#define VV_DEFAULT_WIDTH  640
#define VV_DEFAULT_HEIGHT 480

struct VV_DEVICE
{
    HANDLE handle;
    BOOL encoder;
    unsigned int command_queue_size; /* descriptors of the command virtqueue, 0 when unknown */
};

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
    *out = stream;
    return VV_OK;

DestroyInputs:
    vv_destroy_resources(stream, VIRTIO_VIDEO_QUEUE_TYPE_INPUT);
DestroyStream:
    vv_release_stream(stream);
    return rc;
}

void vv_destroy(VV_STREAM *stream)
{
    if (stream == NULL)
    {
        return;
    }
    vv_destroy_resources(stream, VIRTIO_VIDEO_QUEUE_TYPE_INPUT);
    vv_release_stream(stream);
}

size_t vv_get_input_buffer_size(VV_STREAM *stream)
{
    return stream->input_buffer_size;
}
