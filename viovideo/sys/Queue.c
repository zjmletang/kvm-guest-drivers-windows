/*
 * This file dispatches the device control requests of the virtio video driver
 *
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
#include "precomp.h"

#if defined(EVENT_TRACING)
#include "Queue.tmh"
#endif

#ifdef ALLOC_PRAGMA
#pragma alloc_text(PAGE, VioVideoQueueInitialize)
#pragma alloc_text(PAGE, VioVideoEvtFileCleanup)
#endif

#define VIOVIDEO_MAX_RESOURCE_SIZE (256u * 1024u * 1024u)
#define VIOVIDEO_QUEUE_RESP_SIZE   sizeof(struct virtio_video_resource_queue_resp)

static __inline BOOLEAN VioVideoQueueTypeValid(IN ULONG QueueType)
{
    return QueueType == VIRTIO_VIDEO_QUEUE_TYPE_INPUT || QueueType == VIRTIO_VIDEO_QUEUE_TYPE_OUTPUT;
}

static __inline BOOLEAN VioVideoControlValid(IN ULONG Control)
{
    return Control >= VIRTIO_VIDEO_CONTROL_BITRATE && Control <= VIRTIO_VIDEO_CONTROL_PREPEND_SPSPPS_TO_IDR;
}

static NTSTATUS VioVideoGetStream(IN PDEVICE_CONTEXT DevExt,
                                  IN WDFREQUEST Request,
                                  IN ULONG StreamId,
                                  OUT PVIOVIDEO_STREAM *Stream)
{
    *Stream = DevExt->Stream;
    if (*Stream == NULL || (*Stream)->StreamId != StreamId || (*Stream)->FileObject != WdfRequestGetFileObject(Request))
    {
        return STATUS_INVALID_HANDLE;
    }
    return STATUS_SUCCESS;
}

/* Sends a command that carries the stream ID and, optionally, a queue type. Completes the request */
static VOID VioVideoQueueCommand(IN WDFREQUEST Request,
                                 IN PDEVICE_CONTEXT DevExt,
                                 IN ULONG CommandType,
                                 IN BOOLEAN WithQueueType)
{
    NTSTATUS status;
    PVIOVIDEO_QUEUE_INPUT input;
    PVIOVIDEO_STREAM stream;
    PVOID output = NULL;
    SIZE_T outputLength = 0;
    struct virtio_video_queue_command cmd;
    ULONG cmdSize = WithQueueType ? (ULONG)sizeof(cmd) : (ULONG)sizeof(cmd.hdr);
    ULONG len = 0;

    /* Without a queue type the input is the plain stream ID */
    status = WdfRequestRetrieveInputBuffer(Request,
                                           WithQueueType ? sizeof(VIOVIDEO_QUEUE_INPUT) : sizeof(VIOVIDEO_STREAM_INPUT),
                                           (PVOID *)&input,
                                           NULL);
    if (!NT_SUCCESS(status))
    {
        goto Complete;
    }
    if (WithQueueType && !VioVideoQueueTypeValid(input->queue_type))
    {
        status = STATUS_INVALID_PARAMETER;
        goto Complete;
    }
    status = VioVideoGetStream(DevExt, Request, input->stream_id, &stream);
    if (!NT_SUCCESS(status))
    {
        goto Complete;
    }
    status = WdfRequestRetrieveOutputBuffer(Request, sizeof(cmd.hdr), &output, &outputLength);
    if (!NT_SUCCESS(status))
    {
        goto Complete;
    }

    RtlZeroMemory(&cmd, sizeof(cmd));
    cmd.hdr.type = CommandType;
    cmd.hdr.stream_id = stream->StreamId;
    cmd.queue_type = WithQueueType ? input->queue_type : 0;
    status = VioVideoCommandSync(DevExt,
                                 VIRTIO_VIDEO_RESP_OK_NODATA,
                                 &cmd,
                                 cmdSize,
                                 NULL,
                                 0,
                                 output,
                                 (ULONG)outputLength,
                                 &len);
    if (len >= sizeof(cmd.hdr))
    {
        /* A successful command returns the device response header. */
        WdfRequestCompleteWithInformation(Request, status, len);
        return;
    }

Complete:
    WdfRequestComplete(Request, status);
}

static VOID VioVideoIoGetInfo(IN WDFREQUEST Request, IN PDEVICE_CONTEXT DevExt)
{
    NTSTATUS status;
    PVIOVIDEO_DEVICE_INFO info;
    SIZE_T length;

    status = WdfRequestRetrieveOutputBuffer(Request, sizeof(*info), (PVOID *)&info, &length);
    if (!NT_SUCCESS(status))
    {
        WdfRequestComplete(Request, status);
        return;
    }
    if (length < sizeof(*info))
    {
        WdfRequestComplete(Request, STATUS_BUFFER_TOO_SMALL);
        return;
    }
    RtlZeroMemory(info, sizeof(*info));
    info->version = DevExt->Config.version;
    info->max_caps_length = DevExt->CapsSize;
    info->max_resp_length = DevExt->RespSize;
    info->command_queue_size = DevExt->VDevice.VIODevice.info[0].num;
    RtlCopyMemory(info->device_name, DevExt->Config.device_name, sizeof(info->device_name));
    WdfRequestCompleteWithInformation(Request, STATUS_SUCCESS, sizeof(*info));
}

static VOID VioVideoIoQueryCapability(IN WDFREQUEST Request, IN PDEVICE_CONTEXT DevExt)
{
    NTSTATUS status;
    PVIOVIDEO_QUEUE_TYPE_INPUT input;
    PVOID output;
    SIZE_T outputLength;
    struct virtio_video_query_capability cmd;
    ULONG len = 0;

    status = WdfRequestRetrieveInputBuffer(Request, sizeof(*input), (PVOID *)&input, NULL);
    if (!NT_SUCCESS(status))
    {
        goto Complete;
    }
    if (!VioVideoQueueTypeValid(input->queue_type))
    {
        status = STATUS_INVALID_PARAMETER;
        goto Complete;
    }
    status = WdfRequestRetrieveOutputBuffer(Request, sizeof(cmd.hdr), &output, &outputLength);
    if (!NT_SUCCESS(status))
    {
        goto Complete;
    }

    RtlZeroMemory(&cmd, sizeof(cmd));
    cmd.hdr.type = VIRTIO_VIDEO_CMD_QUERY_CAPABILITY;
    cmd.queue_type = input->queue_type;
    status = VioVideoCommandSync(DevExt,
                                 VIRTIO_VIDEO_RESP_OK_QUERY_CAPABILITY,
                                 &cmd,
                                 sizeof(cmd),
                                 NULL,
                                 0,
                                 output,
                                 (ULONG)outputLength,
                                 &len);
    WdfRequestCompleteWithInformation(Request, status, len);
    return;

Complete:
    WdfRequestComplete(Request, status);
}

static VOID VioVideoIoStreamCreate(IN WDFREQUEST Request, IN PDEVICE_CONTEXT DevExt)
{
    NTSTATUS status;
    PVIOVIDEO_STREAM_CREATE_INPUT input;
    PULONG streamId;
    SIZE_T outputLength;
    PVIOVIDEO_STREAM stream;
    struct virtio_video_stream_create cmd;

    status = WdfRequestRetrieveInputBuffer(Request, sizeof(*input), (PVOID *)&input, NULL);
    if (!NT_SUCCESS(status))
    {
        goto Complete;
    }
    status = WdfRequestRetrieveOutputBuffer(Request, sizeof(*streamId), (PVOID *)&streamId, &outputLength);
    if (!NT_SUCCESS(status))
    {
        goto Complete;
    }
    if (input->coded_format < VIRTIO_VIDEO_FORMAT_CODED_MIN || input->coded_format > VIRTIO_VIDEO_FORMAT_CODED_MAX)
    {
        status = STATUS_INVALID_PARAMETER;
        goto Complete;
    }

    if (DevExt->Stream != NULL)
    {
        status = STATUS_DEVICE_BUSY;
        goto Complete;
    }
    stream = VioVideoStreamCreate(DevExt, WdfRequestGetFileObject(Request));
    if (stream == NULL)
    {
        status = STATUS_INSUFFICIENT_RESOURCES;
        goto Complete;
    }

    RtlZeroMemory(&cmd, sizeof(cmd));
    cmd.hdr.type = VIRTIO_VIDEO_CMD_STREAM_CREATE;
    cmd.hdr.stream_id = stream->StreamId;
    cmd.in_mem_type = VIRTIO_VIDEO_MEM_TYPE_GUEST_PAGES;
    cmd.out_mem_type = VIRTIO_VIDEO_MEM_TYPE_GUEST_PAGES;
    cmd.coded_format = input->coded_format;
    RtlCopyMemory(cmd.tag, input->tag, sizeof(cmd.tag));
    cmd.tag[sizeof(cmd.tag) - 1] = 0;

    status = VioVideoCommandSync(DevExt, VIRTIO_VIDEO_RESP_OK_NODATA, &cmd, sizeof(cmd), NULL, 0, NULL, 0, NULL);
    if (!NT_SUCCESS(status))
    {
        VioVideoStreamDestroy(DevExt, stream);
        goto Complete;
    }

    *streamId = stream->StreamId;
    WdfRequestCompleteWithInformation(Request, STATUS_SUCCESS, sizeof(*streamId));
    return;

Complete:
    WdfRequestComplete(Request, status);
}

static VOID VioVideoIoStreamDestroy(IN WDFREQUEST Request, IN PDEVICE_CONTEXT DevExt)
{
    NTSTATUS status;
    PVIOVIDEO_STREAM_INPUT input;
    PVIOVIDEO_STREAM stream;

    status = WdfRequestRetrieveInputBuffer(Request, sizeof(*input), (PVOID *)&input, NULL);
    if (!NT_SUCCESS(status))
    {
        WdfRequestComplete(Request, status);
        return;
    }
    status = VioVideoGetStream(DevExt, Request, input->stream_id, &stream);
    if (!NT_SUCCESS(status))
    {
        WdfRequestComplete(Request, status);
        return;
    }

    status = VioVideoCloseStream(DevExt, stream);
    WdfRequestComplete(Request, status);
}

static VOID VioVideoIoResourceCreate(IN WDFREQUEST Request, IN PDEVICE_CONTEXT DevExt)
{
    NTSTATUS status;
    PVIOVIDEO_RESOURCE_CREATE_INPUT input;
    PULONG resourceId;
    SIZE_T outputLength;
    PVIOVIDEO_STREAM stream;
    PVIOVIDEO_RESOURCE resource;
    PHYSICAL_ADDRESS pa;
    struct virtio_video_resource_create cmd;
    struct virtio_video_mem_entry entry;

    status = WdfRequestRetrieveInputBuffer(Request, sizeof(*input), (PVOID *)&input, NULL);
    if (!NT_SUCCESS(status))
    {
        goto Complete;
    }
    status = WdfRequestRetrieveOutputBuffer(Request, sizeof(*resourceId), (PVOID *)&resourceId, &outputLength);
    if (!NT_SUCCESS(status))
    {
        goto Complete;
    }
    if (!VioVideoQueueTypeValid(input->queue_type) || input->num_planes != 1 || input->plane_offsets[0] != 0 ||
        input->plane_sizes[0] == 0 || input->plane_sizes[0] > VIOVIDEO_MAX_RESOURCE_SIZE)
    {
        status = STATUS_INVALID_PARAMETER;
        goto Complete;
    }
    status = VioVideoGetStream(DevExt, Request, input->stream_id, &stream);
    if (!NT_SUCCESS(status))
    {
        goto Complete;
    }

    resource = VioVideoResourceCreate(DevExt, stream, input->queue_type, input->plane_sizes[0]);
    if (resource == NULL)
    {
        status = STATUS_INSUFFICIENT_RESOURCES;
        goto Complete;
    }
    pa = VirtIOWdfDeviceGetPhysicalAddress(&DevExt->VDevice.VIODevice, resource->Va);
    RtlZeroMemory(&cmd, sizeof(cmd));
    cmd.hdr.type = VIRTIO_VIDEO_CMD_RESOURCE_CREATE;
    cmd.hdr.stream_id = stream->StreamId;
    cmd.queue_type = input->queue_type;
    cmd.resource_id = resource->ResourceId;
    cmd.planes_layout = VIRTIO_VIDEO_PLANES_LAYOUT_SINGLE_BUFFER;
    cmd.num_planes = 1;
    cmd.num_entries[0] = 1;
    RtlZeroMemory(&entry, sizeof(entry));
    entry.addr = pa.QuadPart;
    entry.length = input->plane_sizes[0];

    status = VioVideoCommandSync(DevExt,
                                 VIRTIO_VIDEO_RESP_OK_NODATA,
                                 &cmd,
                                 sizeof(cmd),
                                 &entry,
                                 sizeof(entry),
                                 NULL,
                                 0,
                                 NULL);
    if (!NT_SUCCESS(status))
    {
        if (!DevExt->Failed)
        {
            VioVideoResourceRetire(DevExt, resource);
        }
        goto Complete;
    }

    *resourceId = resource->ResourceId;
    WdfRequestCompleteWithInformation(Request, STATUS_SUCCESS, sizeof(*resourceId));
    return;

Complete:
    WdfRequestComplete(Request, status);
}

static VOID VioVideoIoResourceQueue(IN WDFREQUEST Request, IN PDEVICE_CONTEXT DevExt)
{
    NTSTATUS status;
    PVIOVIDEO_RESOURCE_QUEUE_INPUT input;
    SIZE_T inputLength, outputLength;
    PVOID output;
    PVIOVIDEO_STREAM stream;
    PVIOVIDEO_RESOURCE resource;
    struct virtio_video_resource_queue cmd;
    ULONG dataBytes = 0;

    status = WdfRequestRetrieveInputBuffer(Request, sizeof(*input), (PVOID *)&input, &inputLength);
    if (!NT_SUCCESS(status))
    {
        goto Complete;
    }
    status = WdfRequestRetrieveOutputBuffer(Request, VIOVIDEO_QUEUE_RESP_SIZE, &output, &outputLength);
    if (!NT_SUCCESS(status))
    {
        goto Complete;
    }
    if (!VioVideoQueueTypeValid(input->queue_type) || input->num_data_sizes != 1)
    {
        status = STATUS_INVALID_PARAMETER;
        goto Complete;
    }
    status = VioVideoGetStream(DevExt, Request, input->stream_id, &stream);
    if (!NT_SUCCESS(status))
    {
        goto Complete;
    }
    resource = VioVideoResourceFind(stream, input->resource_id, input->queue_type);
    if (resource == NULL)
    {
        status = STATUS_INVALID_HANDLE;
        goto Complete;
    }

    if (resource->Busy)
    {
        status = STATUS_DEVICE_BUSY;
        goto Complete;
    }
    if (input->queue_type == VIRTIO_VIDEO_QUEUE_TYPE_INPUT)
    {
        /* The data to process follows the input structure */
        if (input->data_bytes > resource->Size || input->data_sizes[0] != input->data_bytes ||
            inputLength - sizeof(*input) < input->data_bytes)
        {
            status = STATUS_INVALID_PARAMETER;
            goto Complete;
        }
        if (input->data_bytes > 0)
        {
            RtlCopyMemory(resource->Va, (PUCHAR)input + sizeof(*input), input->data_bytes);
        }
    }
    else
    {
        if (input->data_sizes[0] != 0 || input->data_bytes > resource->Size ||
            input->data_bytes > outputLength - VIOVIDEO_QUEUE_RESP_SIZE)
        {
            status = STATUS_INVALID_PARAMETER;
            goto Complete;
        }
        /* The processed data follows the response in the output buffer */
        dataBytes = (ULONG)min(outputLength - VIOVIDEO_QUEUE_RESP_SIZE, resource->Size);
        if (input->data_bytes > 0)
        {
            dataBytes = min(dataBytes, input->data_bytes);
        }
        /* The caller may need the entire plane for self-delimiting
         * bitstreams when the device omits the encoded byte count. */
        if (DevExt->Encoder)
        {
            RtlZeroMemory(resource->Va, resource->Size);
        }
    }

    RtlZeroMemory(&cmd, sizeof(cmd));
    cmd.hdr.type = VIRTIO_VIDEO_CMD_RESOURCE_QUEUE;
    cmd.hdr.stream_id = stream->StreamId;
    cmd.queue_type = input->queue_type;
    cmd.resource_id = resource->ResourceId;
    cmd.timestamp = (input->queue_type == VIRTIO_VIDEO_QUEUE_TYPE_INPUT) ? input->timestamp : 0;
    cmd.num_data_sizes = input->num_data_sizes;
    cmd.data_sizes[0] = input->data_sizes[0];

    status = VioVideoResourceQueueAsync(DevExt, resource, &cmd, Request, output, outputLength, dataBytes);
    if (NT_SUCCESS(status))
    {
        return;
    }

Complete:
    WdfRequestComplete(Request, status);
}

static VOID VioVideoIoResourceDestroyAll(IN WDFREQUEST Request, IN PDEVICE_CONTEXT DevExt)
{
    NTSTATUS status;
    PVIOVIDEO_QUEUE_INPUT input;
    PVIOVIDEO_STREAM stream;
    struct virtio_video_queue_command cmd;

    status = WdfRequestRetrieveInputBuffer(Request, sizeof(*input), (PVOID *)&input, NULL);
    if (!NT_SUCCESS(status))
    {
        WdfRequestComplete(Request, status);
        return;
    }
    if (!VioVideoQueueTypeValid(input->queue_type))
    {
        WdfRequestComplete(Request, STATUS_INVALID_PARAMETER);
        return;
    }
    status = VioVideoGetStream(DevExt, Request, input->stream_id, &stream);
    if (!NT_SUCCESS(status))
    {
        WdfRequestComplete(Request, status);
        return;
    }

    RtlZeroMemory(&cmd, sizeof(cmd));
    cmd.hdr.type = VIRTIO_VIDEO_CMD_RESOURCE_DESTROY_ALL;
    cmd.hdr.stream_id = stream->StreamId;
    cmd.queue_type = input->queue_type;
    status = VioVideoCommandSync(DevExt, VIRTIO_VIDEO_RESP_OK_NODATA, &cmd, sizeof(cmd), NULL, 0, NULL, 0, NULL);

    if (NT_SUCCESS(status))
    {
        VioVideoResourceDestroyAll(DevExt, stream, cmd.queue_type);
    }
    WdfRequestComplete(Request, status);
}

static VOID VioVideoIoGetParams(IN WDFREQUEST Request, IN PDEVICE_CONTEXT DevExt)
{
    NTSTATUS status;
    PVIOVIDEO_QUEUE_INPUT input;
    PVIOVIDEO_STREAM stream;
    PVOID output;
    SIZE_T outputLength;
    struct virtio_video_queue_command cmd;
    ULONG len = 0;

    status = WdfRequestRetrieveInputBuffer(Request, sizeof(*input), (PVOID *)&input, NULL);
    if (!NT_SUCCESS(status))
    {
        goto Complete;
    }
    if (!VioVideoQueueTypeValid(input->queue_type))
    {
        status = STATUS_INVALID_PARAMETER;
        goto Complete;
    }
    status = VioVideoGetStream(DevExt, Request, input->stream_id, &stream);
    if (!NT_SUCCESS(status))
    {
        goto Complete;
    }
    status = WdfRequestRetrieveOutputBuffer(Request,
                                            sizeof(struct virtio_video_get_params_resp),
                                            &output,
                                            &outputLength);
    if (!NT_SUCCESS(status))
    {
        goto Complete;
    }

    RtlZeroMemory(&cmd, sizeof(cmd));
    cmd.hdr.type = VIRTIO_VIDEO_CMD_GET_PARAMS_EXT;
    cmd.hdr.stream_id = stream->StreamId;
    cmd.queue_type = input->queue_type;
    status = VioVideoCommandSync(DevExt,
                                 VIRTIO_VIDEO_RESP_OK_GET_PARAMS,
                                 &cmd,
                                 sizeof(cmd),
                                 NULL,
                                 0,
                                 output,
                                 (ULONG)outputLength,
                                 &len);
    WdfRequestCompleteWithInformation(Request, status, len);
    return;

Complete:
    WdfRequestComplete(Request, status);
}

static VOID VioVideoIoSetParams(IN WDFREQUEST Request, IN PDEVICE_CONTEXT DevExt)
{
    NTSTATUS status;
    PVIOVIDEO_SET_PARAMS_INPUT input;
    PVIOVIDEO_STREAM stream;
    struct virtio_video_set_params cmd;

    status = WdfRequestRetrieveInputBuffer(Request, sizeof(*input), (PVOID *)&input, NULL);
    if (!NT_SUCCESS(status))
    {
        WdfRequestComplete(Request, status);
        return;
    }
    if (!VioVideoQueueTypeValid(input->params.queue_type) || input->params.num_planes != 1)
    {
        WdfRequestComplete(Request, STATUS_INVALID_PARAMETER);
        return;
    }
    status = VioVideoGetStream(DevExt, Request, input->stream_id, &stream);
    if (!NT_SUCCESS(status))
    {
        WdfRequestComplete(Request, status);
        return;
    }

    RtlZeroMemory(&cmd, sizeof(cmd));
    cmd.hdr.type = VIRTIO_VIDEO_CMD_SET_PARAMS_EXT;
    cmd.hdr.stream_id = stream->StreamId;
    cmd.params = input->params;
    status = VioVideoCommandSync(DevExt, VIRTIO_VIDEO_RESP_OK_NODATA, &cmd, sizeof(cmd), NULL, 0, NULL, 0, NULL);
    WdfRequestComplete(Request, status);
}

static VOID VioVideoIoQueryControl(IN WDFREQUEST Request, IN PDEVICE_CONTEXT DevExt)
{
    NTSTATUS status;
    PVIOVIDEO_CONTROL_INPUT input;
    PVOID output;
    SIZE_T outputLength;
    struct virtio_video_query_control cmd;
    ULONG len = 0;

    status = WdfRequestRetrieveInputBuffer(Request, sizeof(*input), (PVOID *)&input, NULL);
    if (!NT_SUCCESS(status))
    {
        goto Complete;
    }
    if (!VioVideoControlValid(input->control))
    {
        status = STATUS_INVALID_PARAMETER;
        goto Complete;
    }
    status = WdfRequestRetrieveOutputBuffer(Request, sizeof(cmd.hdr), &output, &outputLength);
    if (!NT_SUCCESS(status))
    {
        goto Complete;
    }

    RtlZeroMemory(&cmd, sizeof(cmd));
    cmd.hdr.type = VIRTIO_VIDEO_CMD_QUERY_CONTROL;
    cmd.control = input->control;
    cmd.format = input->format;
    status = VioVideoCommandSync(DevExt,
                                 VIRTIO_VIDEO_RESP_OK_QUERY_CONTROL,
                                 &cmd,
                                 sizeof(cmd),
                                 NULL,
                                 0,
                                 output,
                                 (ULONG)outputLength,
                                 &len);
    WdfRequestCompleteWithInformation(Request, status, len);
    return;

Complete:
    WdfRequestComplete(Request, status);
}

static VOID VioVideoIoGetControl(IN WDFREQUEST Request, IN PDEVICE_CONTEXT DevExt)
{
    NTSTATUS status;
    PVIOVIDEO_CONTROL_INPUT input;
    PVIOVIDEO_STREAM stream;
    PVOID output;
    SIZE_T outputLength;
    struct virtio_video_get_control cmd;
    ULONG len = 0;

    status = WdfRequestRetrieveInputBuffer(Request, sizeof(*input), (PVOID *)&input, NULL);
    if (!NT_SUCCESS(status))
    {
        goto Complete;
    }
    if (!VioVideoControlValid(input->control))
    {
        status = STATUS_INVALID_PARAMETER;
        goto Complete;
    }
    status = VioVideoGetStream(DevExt, Request, input->stream_id, &stream);
    if (!NT_SUCCESS(status))
    {
        goto Complete;
    }
    status = WdfRequestRetrieveOutputBuffer(Request,
                                            sizeof(struct virtio_video_get_control_resp),
                                            &output,
                                            &outputLength);
    if (!NT_SUCCESS(status))
    {
        goto Complete;
    }

    RtlZeroMemory(&cmd, sizeof(cmd));
    cmd.hdr.type = VIRTIO_VIDEO_CMD_GET_CONTROL;
    cmd.hdr.stream_id = stream->StreamId;
    cmd.control = input->control;
    status = VioVideoCommandSync(DevExt,
                                 VIRTIO_VIDEO_RESP_OK_GET_CONTROL,
                                 &cmd,
                                 sizeof(cmd),
                                 NULL,
                                 0,
                                 output,
                                 (ULONG)outputLength,
                                 &len);
    WdfRequestCompleteWithInformation(Request, status, len);
    return;

Complete:
    WdfRequestComplete(Request, status);
}

static VOID VioVideoIoSetControl(IN WDFREQUEST Request, IN PDEVICE_CONTEXT DevExt)
{
    NTSTATUS status;
    PVIOVIDEO_SET_CONTROL_INPUT input;
    PVIOVIDEO_STREAM stream;
    struct
    {
        struct virtio_video_set_control cmd;
        UINT64 value;
    } cmd;

    status = WdfRequestRetrieveInputBuffer(Request, sizeof(*input), (PVOID *)&input, NULL);
    if (!NT_SUCCESS(status))
    {
        WdfRequestComplete(Request, status);
        return;
    }
    if (!VioVideoControlValid(input->control))
    {
        WdfRequestComplete(Request, STATUS_INVALID_PARAMETER);
        return;
    }
    status = VioVideoGetStream(DevExt, Request, input->stream_id, &stream);
    if (!NT_SUCCESS(status))
    {
        WdfRequestComplete(Request, status);
        return;
    }

    /* Every control value is a 32-bit value followed by padding */
    RtlZeroMemory(&cmd, sizeof(cmd));
    cmd.cmd.hdr.type = VIRTIO_VIDEO_CMD_SET_CONTROL;
    cmd.cmd.hdr.stream_id = stream->StreamId;
    cmd.cmd.control = input->control;
    cmd.value = input->value;
    status = VioVideoCommandSync(DevExt, VIRTIO_VIDEO_RESP_OK_NODATA, &cmd, sizeof(cmd), NULL, 0, NULL, 0, NULL);
    WdfRequestComplete(Request, status);
}

/* Unmark under the same lock used by cancellation. A cancelled request
 * belongs to EvtRequestCancel and must never be touched again here. */
static WDFREQUEST VioVideoClaimRequest(WDFREQUEST *Slot)
{
    WDFREQUEST request = *Slot;
    *Slot = NULL;
    if (request != NULL && WdfRequestUnmarkCancelable(request) == STATUS_CANCELLED)
    {
        return NULL;
    }
    return request;
}

VOID VioVideoCancelEvent(PDEVICE_CONTEXT DevExt)
{
    WDFREQUEST request;

    WdfSpinLockAcquire(DevExt->EventQueueLock);
    request = VioVideoClaimRequest(&DevExt->EventRequest);
    WdfSpinLockRelease(DevExt->EventQueueLock);
    if (request != NULL)
    {
        WdfRequestComplete(request, STATUS_CANCELLED);
    }
}

VOID VioVideoDeliverEvents(PDEVICE_CONTEXT DevExt)
{
    WDFREQUEST request = NULL;
    struct virtio_video_event event;
    PVOID output;
    NTSTATUS status;

    WdfSpinLockAcquire(DevExt->EventQueueLock);
    if (DevExt->EventRingCount != 0)
    {
        request = VioVideoClaimRequest(&DevExt->EventRequest);
        if (request != NULL)
        {
            event = DevExt->EventRing[DevExt->EventRingHead];
            DevExt->EventRingHead = (DevExt->EventRingHead + 1) % VIOVIDEO_EVENT_RING_SIZE;
            DevExt->EventRingCount--;
        }
    }
    WdfSpinLockRelease(DevExt->EventQueueLock);
    if (request != NULL)
    {
        status = WdfRequestRetrieveOutputBuffer(request, sizeof(event), &output, NULL);
        if (NT_SUCCESS(status))
        {
            RtlCopyMemory(output, &event, sizeof(event));
        }
        WdfRequestCompleteWithInformation(request, status, NT_SUCCESS(status) ? sizeof(event) : 0);
    }
}

static VOID VioVideoIoGetEvent(WDFREQUEST Request, PDEVICE_CONTEXT DevExt)
{
    NTSTATUS status;
    PVOID output;

    status = WdfRequestRetrieveOutputBuffer(Request, sizeof(struct virtio_video_event), &output, NULL);
    if (NT_SUCCESS(status))
    {
        WdfSpinLockAcquire(DevExt->EventQueueLock);
        status = STATUS_DEVICE_BUSY;
        if (DevExt->EventRequest == NULL)
        {
            status = WdfRequestMarkCancelableEx(Request, VioVideoEvtRequestCancel);
            if (NT_SUCCESS(status))
            {
                DevExt->EventRequest = Request;
            }
        }
        WdfSpinLockRelease(DevExt->EventQueueLock);
    }
    if (NT_SUCCESS(status))
    {
        VioVideoDeliverEvents(DevExt);
    }
    else
    {
        WdfRequestComplete(Request, status);
    }
}

VOID VioVideoEvtIoDeviceControl(IN WDFQUEUE Queue,
                                IN WDFREQUEST Request,
                                IN size_t OutputBufferLength,
                                IN size_t InputBufferLength,
                                IN ULONG IoControlCode)
{
    WDFDEVICE device = WdfIoQueueGetDevice(Queue);
    PDEVICE_CONTEXT devCtx = GetDeviceContext(device);
    WDFFILEOBJECT file = WdfRequestGetFileObject(Request);

    UNREFERENCED_PARAMETER(OutputBufferLength);
    UNREFERENCED_PARAMETER(InputBufferLength);

    TraceEvents(TRACE_LEVEL_VERBOSE, DBG_IOCTLS, "%s code 0x%08x\n", __FUNCTION__, IoControlCode);

    WdfWaitLockAcquire(devCtx->StreamLock, NULL);
    if (!devCtx->Ready || devCtx->Failed || file == NULL || GetVideoFile(file)->Closing)
    {
        WdfWaitLockRelease(devCtx->StreamLock);
        WdfRequestComplete(Request, STATUS_DEVICE_NOT_READY);
        return;
    }
    switch (IoControlCode)
    {
        case IOCTL_VIOVIDEO_GET_INFO:
            VioVideoIoGetInfo(Request, devCtx);
            break;
        case IOCTL_VIOVIDEO_QUERY_CAPABILITY:
            VioVideoIoQueryCapability(Request, devCtx);
            break;
        case IOCTL_VIOVIDEO_STREAM_CREATE:
            VioVideoIoStreamCreate(Request, devCtx);
            break;
        case IOCTL_VIOVIDEO_STREAM_DESTROY:
            VioVideoIoStreamDestroy(Request, devCtx);
            break;
        case IOCTL_VIOVIDEO_STREAM_DRAIN:
            VioVideoQueueCommand(Request, devCtx, VIRTIO_VIDEO_CMD_STREAM_DRAIN, FALSE);
            break;
        case IOCTL_VIOVIDEO_RESOURCE_CREATE:
            VioVideoIoResourceCreate(Request, devCtx);
            break;
        case IOCTL_VIOVIDEO_RESOURCE_QUEUE:
            VioVideoIoResourceQueue(Request, devCtx);
            break;
        case IOCTL_VIOVIDEO_RESOURCE_DESTROY_ALL:
            VioVideoIoResourceDestroyAll(Request, devCtx);
            break;
        case IOCTL_VIOVIDEO_QUEUE_CLEAR:
            VioVideoQueueCommand(Request, devCtx, VIRTIO_VIDEO_CMD_QUEUE_CLEAR, TRUE);
            break;
        case IOCTL_VIOVIDEO_GET_PARAMS:
            VioVideoIoGetParams(Request, devCtx);
            break;
        case IOCTL_VIOVIDEO_SET_PARAMS:
            VioVideoIoSetParams(Request, devCtx);
            break;
        case IOCTL_VIOVIDEO_QUERY_CONTROL:
            VioVideoIoQueryControl(Request, devCtx);
            break;
        case IOCTL_VIOVIDEO_GET_CONTROL:
            VioVideoIoGetControl(Request, devCtx);
            break;
        case IOCTL_VIOVIDEO_SET_CONTROL:
            VioVideoIoSetControl(Request, devCtx);
            break;
        case IOCTL_VIOVIDEO_GET_EVENT:
            VioVideoIoGetEvent(Request, devCtx);
            break;
        default:
            TraceEvents(TRACE_LEVEL_WARNING, DBG_IOCTLS, "%s unknown code 0x%08x\n", __FUNCTION__, IoControlCode);
            WdfRequestComplete(Request, STATUS_INVALID_DEVICE_REQUEST);
            break;
    }
    WdfWaitLockRelease(devCtx->StreamLock);
}

/* Walk both lists: a descriptor remains cancelable until the passive
 * completion worker has claimed it. NULL matches all requests on cleanup. */
static WDFREQUEST VioVideoDetachCommand(PDEVICE_CONTEXT DevExt, WDFREQUEST Request, BOOLEAN CancelCallback)
{
    PLIST_ENTRY lists[] = {&DevExt->CmdPendingList, &DevExt->CmdDoneList};
    PLIST_ENTRY link;
    ULONG i;
    WDFREQUEST found = NULL;

    WdfSpinLockAcquire(DevExt->CmdQueueLock);
    for (i = 0; i < RTL_NUMBER_OF(lists); i++)
    {
        for (link = lists[i]->Flink; link != lists[i]; link = link->Flink)
        {
            PVIOVIDEO_CMD_ENTRY cmd = CONTAINING_RECORD(link, VIOVIDEO_CMD_ENTRY, ListEntry);
            if (cmd->Request != NULL && (Request == NULL || cmd->Request == Request))
            {
                if (CancelCallback)
                {
                    found = cmd->Request;
                    cmd->Request = NULL;
                }
                else
                {
                    found = VioVideoClaimRequest(&cmd->Request);
                }
                if (found != NULL)
                {
                    goto Exit;
                }
            }
        }
    }
Exit:
    WdfSpinLockRelease(DevExt->CmdQueueLock);
    return found;
}

VOID VioVideoEvtRequestCancel(WDFREQUEST Request)
{
    PDEVICE_CONTEXT devCtx = GetDeviceContext(WdfIoQueueGetDevice(WdfRequestGetIoQueue(Request)));

    WdfSpinLockAcquire(devCtx->EventQueueLock);
    if (devCtx->EventRequest == Request)
    {
        devCtx->EventRequest = NULL;
    }
    WdfSpinLockRelease(devCtx->EventQueueLock);
    VioVideoDetachCommand(devCtx, Request, TRUE);
    WdfRequestComplete(Request, STATUS_CANCELLED);
}

VOID VioVideoEvtIoStop(WDFQUEUE Queue, WDFREQUEST Request, ULONG ActionFlags)
{
    PDEVICE_CONTEXT devCtx = GetDeviceContext(WdfIoQueueGetDevice(Queue));
    WDFREQUEST owned = NULL;

    UNREFERENCED_PARAMETER(ActionFlags);
    WdfWaitLockAcquire(devCtx->StreamLock, NULL);
    WdfSpinLockAcquire(devCtx->EventQueueLock);
    if (devCtx->EventRequest == Request)
    {
        owned = VioVideoClaimRequest(&devCtx->EventRequest);
    }
    WdfSpinLockRelease(devCtx->EventQueueLock);
    if (owned == NULL)
    {
        owned = VioVideoDetachCommand(devCtx, Request, FALSE);
    }
    WdfWaitLockRelease(devCtx->StreamLock);
    /* A request already claimed by a concurrent callback completes there. */
    if (owned != NULL)
    {
        WdfRequestComplete(owned, STATUS_CANCELLED);
    }
}

VOID VioVideoEvtFileCleanup(WDFFILEOBJECT FileObject)
{
    PDEVICE_CONTEXT devCtx = GetDeviceContext(WdfFileObjectGetDevice(FileObject));
    WDFREQUEST request;

    PAGED_CODE();
    WdfWaitLockAcquire(devCtx->StreamLock, NULL);
    GetVideoFile(FileObject)->Closing = TRUE;
    VioVideoCancelEvent(devCtx);
    while ((request = VioVideoDetachCommand(devCtx, NULL, FALSE)) != NULL)
    {
        WdfRequestComplete(request, STATUS_CANCELLED);
    }
    if (devCtx->Stream != NULL && devCtx->Ready && !devCtx->Failed &&
        !NT_SUCCESS(VioVideoCloseStream(devCtx, devCtx->Stream)))
    {
        VioVideoFailDevice(devCtx);
    }
    WdfWaitLockRelease(devCtx->StreamLock);
}

NTSTATUS VioVideoQueueInitialize(IN WDFDEVICE Device)
{
    NTSTATUS status;
    WDF_IO_QUEUE_CONFIG queueConfig;

    PAGED_CODE();

    TraceEvents(TRACE_LEVEL_INFORMATION, DBG_PNP, "--> %s\n", __FUNCTION__);

    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&queueConfig, WdfIoQueueDispatchParallel);
    queueConfig.EvtIoDeviceControl = VioVideoEvtIoDeviceControl;
    queueConfig.EvtIoStop = VioVideoEvtIoStop;

    status = WdfIoQueueCreate(Device, &queueConfig, WDF_NO_OBJECT_ATTRIBUTES, WDF_NO_HANDLE);
    if (!NT_SUCCESS(status))
    {
        TraceEvents(TRACE_LEVEL_ERROR, DBG_PNP, "WdfIoQueueCreate failed 0x%08x\n", status);
    }

    TraceEvents(TRACE_LEVEL_INFORMATION, DBG_PNP, "<-- %s\n", __FUNCTION__);
    return status;
}
