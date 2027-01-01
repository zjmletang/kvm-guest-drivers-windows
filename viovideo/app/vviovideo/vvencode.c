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
 * Encode tightly packed YUV420 frames with the virtio-video FWHT encoder.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "vviovideo.h"

static unsigned int Dimension(const char *text)
{
    char *end;
    unsigned long n = strtoul(text, &end, 10);
    return (*text >= '0' && *text <= '9' && *end == 0 && n <= 16384 && !(n & 1)) ? (unsigned int)n : 0;
}

int main(int argc, char **argv)
{
    VV_DEVICE *device = NULL;
    VV_STREAM *stream = NULL;
    FILE *input = NULL, *output = NULL, *sizes = NULL;
    VV_FRAME packet = {0};
    unsigned int width, height, count = 0;
    char path[1024];
    BYTE *raw = NULL;
    size_t frameSize, n;
    int rc, result = 1;

    if (argc != 5 || !(width = Dimension(argv[3])) || !(height = Dimension(argv[4])))
    {
        fprintf(stderr, "usage: vvencode input.yuv output.fwht width height\n");
        return 1;
    }
    rc = snprintf(path, sizeof(path), "%s.sizes", argv[2]);
    if (rc < 0 || (size_t)rc >= sizeof(path))
    {
        return 1;
    }
    frameSize = (size_t)width * height * 3 / 2;
    input = fopen(argv[1], "rb");
    if (!input || _fseeki64(input, 0, SEEK_END) != 0 || _ftelli64(input) <= 0 || _ftelli64(input) % frameSize ||
        _fseeki64(input, 0, SEEK_SET) != 0)
    {
        fprintf(stderr, "expected a nonempty file of whole YUV420 frames\n");
        goto Out;
    }
    device = vv_open_encoder();
    if (!device)
    {
        fprintf(stderr, "cannot open encoder\n");
        goto Out;
    }
    rc = vv_create_fwht_encoder(device, width, height, &stream);
    if (rc != VV_OK)
    {
        fprintf(stderr, "encoder setup failed (%d)\n", rc);
        goto Out;
    }
    raw = (BYTE *)malloc(frameSize);
    output = fopen(argv[2], "wbx");
    if (output)
    {
        sizes = fopen(path, "wx");
    }
    if (!raw || !output || !sizes)
    {
        fprintf(stderr, "cannot allocate frame or create new output files\n");
        goto Out;
    }
    while ((n = fread(raw, 1, frameSize, input)) != 0)
    {
        if (n != frameSize)
        {
            goto Out;
        }
        rc = vv_encode_fwht(stream, raw, n, &packet);
        if (rc == VV_ERROR_TOO_LARGE && !packet.data)
        {
            packet.data = malloc(packet.size);
            if (!packet.data)
            {
                goto Out;
            }
            packet.capacity = packet.size;
            rc = vv_encode_fwht(stream, raw, n, &packet);
        }
        if (rc != VV_OK || fwrite(packet.data, 1, packet.size, output) != packet.size ||
            fprintf(sizes, "%zu\n", packet.size) < 0)
        {
            fprintf(stderr, "encoding or writing frame %u failed (%d)\n", count, rc);
            goto Out;
        }
        ++count;
    }
    if (count && feof(input) && !ferror(input))
    {
        result = 0;
    }

Out:
    if (input)
    {
        fclose(input);
    }
    if (output && fclose(output) != 0)
    {
        result = 1;
    }
    if (sizes && fclose(sizes) != 0)
    {
        result = 1;
    }
    if (!result)
    {
        printf("encoded %u frames into %s\n", count, argv[2]);
    }
    else
    {
        if (output)
        {
            remove(argv[2]);
        }
        if (sizes)
        {
            remove(path);
        }
    }
    free(raw);
    free(packet.data);
    vv_destroy(stream);
    vv_close(device);
    return result;
}
