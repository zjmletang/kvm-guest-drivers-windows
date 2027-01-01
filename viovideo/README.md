# viovideo

`viovideo.sys` is a KMDF driver for the virtio-video decoder (virtio ID
31, PCI `1af4:105f`). It targets the v3 extended **draft** implemented by
the reference [vhost-user-video device](https://github.com/aesteve-rh/qemu/tree/1c53602486c5ba2e7afadf07eec11e3ee0979b45/tools/vhost-user-video).
The encoder (ID 30) is outside the scope of this driver.

## Build

Use a virtio-win build environment as described in the repository README.
From the `viovideo` directory, run `build_AllNoSdv.bat` for normal builds or
`buildAll.bat` for the additional driver checks. For a single configuration,
for example, run the following from a Windows developer command prompt.

```bat
set VIRTIO_WIN_NO_ARM=1
call build_AllNoSdv.bat Win11 x64
```

The standalone solution puts the package, `viovideo-test.exe` and
`vvdecode.exe` in `Install\Win11\amd64` for this configuration. Install a
signed package on the guest with `pnputil /add-driver viovideo.inf /install`.

## Interface and lifetime

Open `GUID_DEVINTERFACE_VIOVIDEO` for read and write with
`FILE_FLAG_OVERLAPPED`. See [the shared ABI](sys/viovideo.h) for buffer
layouts and [the decoder helper](app/vviovideo/vviovideo.h) for an example
client API. All IOCTLs use buffered I/O. There is one open session, one
stream and at most one pending event read per device. The session owns the
IDs returned by the driver. Recreate the stream after device power loss.

1. Get the configuration and query both queues. INPUT carries compressed
   bytes and OUTPUT carries decoded frames.
2. Create a stream, configure INPUT with the extended parameter commands,
   register resources and queue the first compressed frame.
3. Read the initial resolution event, query OUTPUT parameters, register
   capture buffers and keep posting them while submitting input. A queued
   resource cannot be reused until the device returns it.
4. Drain the stream, receive frames up to EOS, clear both queues and destroy
   resources and the stream. Closing the handle also tears down the session.

Control commands wait for their replies. A timeout requests a device
restart because the device may still have access to registered memory.
Cancelling a buffer request detaches the Windows request without returning
ownership of the DMA buffer. The interrupt DPC handles synchronous replies
and schedules a passive worker to copy decoded data. A control descriptor
chain is reserved so that outstanding buffers cannot exhaust the queue.

## Reproduce the FWHT test

Use the device model and the unmodified C daemon from the same QEMU
revision linked above. They implement the extended v3 command layouts
and let the guest use the Linux stateful V4L2 decoder. Load
`vicodec` with `multiplanar=1` and identify its **stateful decoder** node
with `v4l2-ctl --list-devices`. Substitute that node and a socket path
accessible to QEMU below. Add these options to a VM configured for 4 GiB
of shared guest RAM.

```sh
modprobe vicodec multiplanar=1
vhost-user-video --socket-path=/run/viovideo.sock --v4l2-device=/dev/video1
# In a separate terminal, add these options to the guest launch command
qemu-system-x86_64 ... -m 4G \
  -object memory-backend-memfd,id=mem,size=4G,share=on -numa node,memdev=mem \
  -chardev socket,id=video,path=/run/viovideo.sock \
  -device vhost-user-video-pci,chardev=video
```

The same QEMU PCI device also works for FWHT to YUV420 with the
[rust-vmm staging V4L2 backend](https://github.com/rust-vmm/vhost-device/tree/fdeda5eeff62ae38ffd548a5de150cba5e86ed08/staging/vhost-device-video).
For that test, replace the C daemon with the following command and add
`,queue_reset=off` to the QEMU video device. Use raw format 4 in vvdecode.

```sh
vhost-device-video --socket-path /run/viovideo.sock --v4l2-device /dev/video1 --backend v4l2-decoder
```

Use a complete FWHT elementary stream with one compressed frame size in
decimal bytes per line in `test.fwht.sizes`. The sizes must sum to the
length of `test.fwht`. A single frame can be supplied without the sidecar.
Decode the same input with Linux vicodec for the reference file.

```bat
viovideo-test.exe info
viovideo-test.exe caps
viovideo-test.exe check
vvdecode.exe test.fwht out.yuv 0x1006 4 640 480
fc /b out.yuv ref.yuv
```

Use raw format 3 for NV12, 4 for YUV420 or 5 for YVU420. Generate a
separate reference for each format. With the staging daemon, requesting
NV12 or YVU420 can leave the device configured for YUV420. The library
rejects a mismatched format before posting capture buffers.

The example reports input buffers flagged ERR on stderr. These warnings
can occur on every input with either unmodified daemon even when all
output bytes match. The library exposes
the count via `vv_get_input_errors()` so applications can reject such
streams. Output errors and failed queue requests stop decoding.

`check` exercises invalid buffers, invalid stream IDs and 1,000
cancellations on an idle device. The example requires one output frame
per FWHT input frame and fails on missing EOS. Compare the full output,
including any backend padding. For example, the reference backend can
return 1920x1080 frames with 1088 allocated rows.

## Limits and compatibility

* Version 0 configuration, at least six command descriptors, guest pages,
  single-buffer layout, one contiguous plane at offset zero. The device
  has a budget of 64 registered buffers and 256 MiB of resource data.
  Capability and command responses are capped at 8 KiB.
* The driver advertises the exact writable length for fixed-size replies.
  Capability and control queries retain room for variable-length lists.
  The driver associates queue replies with their submitted descriptors.
  It accepts OK_RESOURCE_QUEUE or OK_NODATA with the complete queue
  payload and a matching or omitted (zero) stream ID. It preserves the
  buffer flags. Events must identify the active stream. The device must
  stop producing events for a stream when it acknowledges destruction.
* The helper reads back the selected capture format before allocating
  buffers. After an invalid-parameter response it requires the requested
  format with unchanged dimensions, crop, stride and single-plane size.
* Runtime coverage is FWHT to single-plane NV12, YUV420 and YVU420 with
  the initial resolution event. Mid-stream resizing, other codecs and hardware
  acceleration have not been qualified. Applications must consume frames
  regularly. The helper stops if queued frame data exceeds 128 MiB.
* The interface is a device IOCTL API. Media Foundation and AVStream
  integration are outside this change.
