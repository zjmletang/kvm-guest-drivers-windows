# viovideo

`viovideo.sys` is a KMDF driver for the virtio-video encoder (virtio ID
30, PCI `1af4:105e`) and decoder (ID 31, PCI `1af4:105f`). It targets the
v3 extended **draft** implemented by the reference
[vhost-user-video device](https://github.com/aesteve-rh/qemu/tree/1c53602486c5ba2e7afadf07eec11e3ee0979b45/tools/vhost-user-video).
The user-mode examples encode planar YUV420 to FWHT and decode FWHT to
NV12, YUV420 or YVU420. This is a software codec test path.

## Build

Use a virtio-win build environment as described in the repository README.
From the `viovideo` directory, run `build_AllNoSdv.bat` for normal builds or
`buildAll.bat` for the additional driver checks. For a single configuration,
for example, run the following from a Windows developer command prompt.

```bat
set VIRTIO_WIN_NO_ARM=1
call build_AllNoSdv.bat Win11 x64
```

The standalone solution puts the package, `viovideo-test.exe`, `vvencode.exe` and
`vvdecode.exe` in `Install\Win11\amd64` for this configuration. Install a
signed package on the guest with `pnputil /add-driver viovideo.inf /install`.

## Interface and lifetime

Open `GUID_DEVINTERFACE_VIOVIDEO_ENCODER` to encode or
`GUID_DEVINTERFACE_VIOVIDEO` to decode. Use read and write access with
`FILE_FLAG_OVERLAPPED`. See [the shared ABI](sys/viovideo.h) for buffer
layouts and [the codec helpers](app/vviovideo/vviovideo.h) for an example
client API. All IOCTLs use buffered I/O. There is one open session, one
stream and at most one pending event read per device. The session owns the
IDs returned by the driver. Recreate the stream after device power loss.

Query the device configuration and both queues first. To encode with
`vv_open_encoder()` and `vv_create_fwht_encoder()` follow these steps.

1. Create an FWHT stream, set INPUT to YUV420 and verify the negotiated
   dimensions, stride and size. Allocate one resource per queue.
2. Pass one tightly packed Y, U, V frame to `vv_encode_fwht()`. The call
   reports the required packet capacity before queuing any data. Retry
   with that capacity if it returns `VV_ERROR_TOO_LARGE`.
3. Each call waits for the raw INPUT and coded OUTPUT to complete. FWHT
   has no delayed pictures. Destroy the stream after the last packet.

To decode with `vv_open()` and the decoder helper follow these steps.

1. INPUT carries compressed bytes and OUTPUT carries decoded frames.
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
and schedules a passive worker to copy output data. A control descriptor
chain is reserved so that outstanding buffers cannot exhaust the queue.

## Reproduce the FWHT round trip

Use the QEMU device model and unmodified C daemon from the revision linked
above. They support the extended v3 messages and expose Linux stateful
V4L2 devices to the guest. Identify the **stateful encoder** and
**stateful decoder** nodes on the host. Substitute their paths below.
Run each daemon in its own terminal with a socket accessible to QEMU.

```sh
modprobe vicodec multiplanar=1
v4l2-ctl --list-devices
vhost-user-video --socket-path=/run/enc.sock --v4l2-device=/dev/video0
vhost-user-video --socket-path=/run/dec.sock --v4l2-device=/dev/video1
```

For a VM with 4 GiB of shared guest RAM, add the following options.
For encoding alone omit the decoder socket and device.

```sh
qemu-system-x86_64 ... -m 4G \
  -object memory-backend-memfd,id=mem,size=4G,share=on -numa node,memdev=mem \
  -chardev socket,id=enc,path=/run/enc.sock \
  -device vhost-user-video-pci,chardev=enc,dev_type=encoder \
  -chardev socket,id=dec,path=/run/dec.sock \
  -device vhost-user-video-pci,chardev=dec
```

Start with a nonempty file of complete 640x480 YUV420 frames (460800
bytes each) in the guest. Use new output paths. The encoder writes both
`test.fwht` and `test.fwht.sizes`. Check packet lengths and compare the
stream to a direct vicodec encode of the same input with the same settings.
Compare decoded bytes against a direct decode of the coded stream. FWHT
can be lossy.

```bat
viovideo-test.exe --encoder info
viovideo-test.exe --encoder caps
viovideo-test.exe --encoder check
vvencode.exe input.yuv test.fwht 640 480
fc /b test.fwht ref.fwht
```

For decoder-only tests use a complete FWHT elementary stream with one compressed frame size in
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
separate reference for each format.

The decoder reports input buffers flagged ERR on stderr. These warnings
can occur on every input with the reference daemon even when all
output bytes match. The library exposes
the count via `vv_get_input_errors()` so applications can reject such
streams. Output errors and failed queue requests stop decoding.

`check` exercises invalid buffers, invalid stream IDs and 1,000
cancellations on an idle device. The decoder requires one output frame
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
* The FWHT encoder checks the coded dimensions and payload length. If
  the reference daemon returns invalid parameter for the coded OUTPUT
  query, the helper uses a vicodec bound of three bytes per pixel plus
  the 44-byte header after validating raw INPUT. When the returned size
  is zero it reads the packet length from the validated FWHT v3 header.
  A conflicting nonzero size fails the call.
* The decoder reads back the selected capture format before allocating
  buffers. After an invalid-parameter response it requires the requested
  format with unchanged dimensions, crop, stride and single-plane size.
* Use aligned input dimensions for encoding, e.g. 640x480 or 1920x1088.
  The encoder rejects changes to the requested input storage layout.
  The decoder handles the initial resolution event and limits queued
  frame data to 128 MiB. Mid-stream resizing, codecs with delayed frames,
  H.264 and hardware acceleration are untested.
* The interface is a device IOCTL API. Media Foundation and AVStream
  integration are outside this change.
