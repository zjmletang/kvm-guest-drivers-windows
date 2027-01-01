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

#ifndef __VVIOVIDEO_H__
#define __VVIOVIDEO_H__

#include <windows.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C"
{
#endif

/* Error codes returned by the functions below */
#define VV_OK              0
#define VV_ERROR           -1 /* see GetLastError() for the IOCTL error */
#define VV_ERROR_NO_DEVICE -2
#define VV_ERROR_INVALID   -3
#define VV_ERROR_TOO_LARGE -4 /* the bitstream chunk does not fit one input buffer */
#define VV_ERROR_DEVICE    -5 /* the device rejected the command */
#define VV_ERROR_TIMEOUT   -6
#define VV_ERROR_STREAM    -7 /* the device reported an error event */

    typedef struct VV_DEVICE VV_DEVICE;
    typedef struct VV_STREAM VV_STREAM;

    /* Decoder configuration, zero fields take the defaults */
    typedef struct _VV_DECODER_PARAMS
    {
        unsigned int coded_format; /* enum virtio_video_format of the bitstream, default FWHT */
        unsigned int raw_format;   /* enum virtio_video_format of the frames, default YUV420 */
        unsigned int width;        /* frame size, default 640x480 */
        unsigned int height;
    } VV_DECODER_PARAMS;

    /* Open the first device with the requested role. vv_open selects a decoder. */
    VV_DEVICE *vv_open(void);
    VV_DEVICE *vv_open_encoder(void);
    void vv_close(VV_DEVICE *device);

    /* Creates a decoder stream. The stream owns the device buffers until vv_destroy() */
    int vv_create_decoder(VV_DEVICE *device, const VV_DECODER_PARAMS *params, VV_STREAM **stream);
    void vv_destroy(VV_STREAM *stream);

    /* Capacity of each compressed input buffer */
    size_t vv_get_input_buffer_size(VV_STREAM *stream);

    /* Device configuration (virtio_video_config) */
    typedef struct _VV_DEVICE_INFO
    {
        unsigned int version;
        unsigned int max_caps_length;
        unsigned int max_resp_length;
        unsigned int command_queue_size; /* descriptors of the command virtqueue */
    } VV_DEVICE_INFO;
    int vv_get_info(VV_DEVICE *device, VV_DEVICE_INFO *info);

#ifdef __cplusplus
}
#endif

#endif /* __VVIOVIDEO_H__ */
