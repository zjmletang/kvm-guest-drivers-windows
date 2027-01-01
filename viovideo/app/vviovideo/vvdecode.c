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
 * Example user of the vviovideo helper library: decodes a bitstream
 * through the viovideo driver and writes the raw frames.
 *
 * usage: vvdecode <input> <output.yuv> [coded_format raw_format width height]
 *        formats are the virtio_video_format values in decimal or 0x hex,
 *        the defaults are FWHT (0x1006), YUV420 (4), 640x480.
 */
#include <windows.h>
#include <stdio.h>
#include <stdlib.h>

#include "vviovideo.h"
#include "..\..\sys\viovideo.h"

/* Consume available frames between submissions, then wait for EOS on drain. */
static int WriteFrames(VV_STREAM *stream, FILE *output, VV_FRAME *frame, unsigned int *frames, int drain)
{
    for (;;)
    {
        int rc = vv_get_frame(stream, frame, drain ? 10000 : 0);
        if (rc == VV_ERROR_TOO_LARGE)
        {
            void *data = realloc(frame->data, frame->size);
            if (data == NULL)
            {
                return 1;
            }
            frame->data = data;
            frame->capacity = frame->size;
            continue;
        }
        if (rc != VV_OK)
        {
            return rc == (drain ? 1 : VV_ERROR_TIMEOUT) ? 0 : 1;
        }
        if (fwrite(frame->data, 1, frame->size, output) != frame->size)
        {
            return 1;
        }
        (*frames)++;
    }
}

int main(int argc, char **argv)
{
    VV_DECODER_PARAMS params = {0};
    VV_DEVICE *device = NULL;
    VV_STREAM *stream = NULL;
    VV_FRAME frame = {0};
    FILE *input = NULL, *sizes = NULL, *output = NULL;
    char path[1024];
    BYTE *data = NULL;
    size_t capacity, chunk;
    long remaining;
    unsigned int frames = 0, submitted = 0;
    int result = 1, n;

    if (argc != 3 && argc != 7)
    {
        fprintf(stderr, "usage: vvdecode <input> <output.yuv> [coded_format raw_format width height]\n");
        return 1;
    }
    if (argc == 7)
    {
        params.coded_format = strtoul(argv[3], NULL, 0);
        params.raw_format = strtoul(argv[4], NULL, 0);
        params.width = strtoul(argv[5], NULL, 0);
        params.height = strtoul(argv[6], NULL, 0);
    }
    n = snprintf(path, sizeof(path), "%s.sizes", argv[1]);
    if (n < 0 || (size_t)n >= sizeof(path))
    {
        return 1;
    }
    input = fopen(argv[1], "rb");
    if (input == NULL || fseek(input, 0, SEEK_END) != 0 || (remaining = ftell(input)) <= 0 ||
        fseek(input, 0, SEEK_SET) != 0)
    {
        fprintf(stderr, "invalid or empty input: %s\n", argv[1]);
        goto Out;
    }
    sizes = fopen(path, "r");
    device = vv_open();
    if (device == NULL || vv_create_decoder(device, &params, &stream) != VV_OK)
    {
        fprintf(stderr, "cannot create decoder\n");
        goto Out;
    }
    capacity = vv_get_input_buffer_size(stream);
    data = (BYTE *)malloc(capacity);
    frame.data = malloc(1);
    frame.capacity = 1;
    if (data == NULL || frame.data == NULL)
    {
        goto Out;
    }
    output = fopen(argv[2], "wbx");
    if (output == NULL)
    {
        fprintf(stderr, "cannot create new output file: %s\n", argv[2]);
        goto Out;
    }

    while (remaining > 0)
    {
        chunk = (size_t)remaining;
        if ((sizes != NULL && fscanf(sizes, "%zu", &chunk) != 1) || chunk == 0 || chunk > capacity ||
            chunk > (size_t)remaining || fread(data, 1, chunk, input) != chunk)
        {
            fprintf(stderr, "bad frame length at frame %u (check %s)\n", submitted, path);
            goto Out;
        }
        if (vv_submit(stream, data, chunk) != VV_OK || WriteFrames(stream, output, &frame, &frames, 0))
        {
            goto Out;
        }
        submitted++;
        remaining -= (long)chunk;
    }
    if (sizes != NULL && (fscanf(sizes, " %*c") != EOF || ferror(sizes)))
    {
        fprintf(stderr, "trailing frame lengths in %s\n", path);
        goto Out;
    }
    if (vv_drain(stream) != VV_OK || WriteFrames(stream, output, &frame, &frames, 1) || frames == 0)
    {
        goto Out;
    }
    if ((!params.coded_format || params.coded_format == VIRTIO_VIDEO_FORMAT_FWHT) && frames != submitted)
    {
        fprintf(stderr, "expected %u FWHT frames, received %u\n", submitted, frames);
        goto Out;
    }
    printf("decoded %u frames into %s\n", frames, argv[2]);
    result = 0;

Out:
    if (stream != NULL && vv_get_input_errors(stream) != 0)
    {
        fprintf(stderr, "warning: decoder flagged %u input buffers with ERR\n", vv_get_input_errors(stream));
    }
    if (output != NULL && fclose(output) != 0)
    {
        result = 1;
    }
    if (result && stream != NULL)
    {
        fprintf(stderr, "decode failed after %u frames (stream error %lu)\n", frames, vv_get_stream_error(stream));
    }
    if (sizes != NULL)
    {
        fclose(sizes);
    }
    if (input != NULL)
    {
        fclose(input);
    }
    free(frame.data);
    free(data);
    if (stream != NULL)
    {
        vv_destroy(stream);
    }
    if (device != NULL)
    {
        vv_close(device);
    }
    return result;
}
