## GRBLHAL I2C IOStream plugin

Adds an I2C IOStream to grblHAL. grblHAL is the I2C host, and an I2C device (for example the Expatria I2C/ESP32 module bridging to the Modulus pendant over ESP-NOW) is read and written through it.
The device pulls the I2C strobe (KPSTR) low while it has data waiting. grblHAL then reads it, so there is no polling.

The stream registers as the MPG stream with realtime character switching:

* Outside MPG mode the main sender (USB, serial, Telnet, WebSocket) keeps control. Realtime commands from the device are acted on immediately (feed hold, cycle start, overrides, jog cancel, status report requests and so on), and replies to them go back to the device.
* `0x8B` (`CMD_MPG_MODE_TOGGLE`) hands full control to the device, and sending it again hands control back. Taking control is only allowed when the controller is idle.
* During a tool change cycle start from the device completes the change the same way as cycle start from the main sender does. It is ignored while jogging. Jog cancel stops the jog and leaves the input buffer of the main sender alone, that may hold the next lines of the job.

### Configuration

In _my_machine.h_:

```c
#define I2C_STREAM_ENABLE   1    // Enable the I2C IOStream.
#define I2C_STROBE_ENABLE   1    // Required, the I2C strobe (KPSTR) input. The pin is assigned by the board map.
//#define I2C_STREAM_ADDRESS 0x4A // 7-bit address of the device, default 0x4A.
```

`I2C_STREAM_ENABLE` without `I2C_STROBE_ENABLE` is a compile error, and so is combining it with a UART MPG stream (`MPG_ENABLE`).

The I2C keypad plugin (`KEYPAD_ENABLE 1`) and the I2C display plugins can be built in as well, but the keypad and the stream can't run at the same time because they use the same strobe. The device found at boot is the one that runs: the keypad initialises first and takes the strobe only if it answers at its address (0x49). If it does, the stream doesn't start and `$I` shows `[PLUGIN:I2C stream v0.07 (strobe in use)]`.

### Wire protocol

All transfers are 32 bytes or less, and the I2C address is 0x4A by default.

**Device -> host.** The device holds the strobe low while data is waiting. On the falling edge grblHAL reads exactly 32 bytes:

| Byte | Content |
|------|---------|
| 0    | Header: bits 0-4 COUNT of valid data bytes (0-31), bit 5 SEQ (toggled for every new frame), bit 6 HALT (informational), bit 7 MORE (further data waiting) |
| 1-31 | Data, COUNT bytes valid |

grblHAL keeps reading frames while MORE is set or the strobe is still asserted, so longer lines span several frames. The device releases the strobe once it has nothing left to send. The host always reads whole frames, its start-up probe included.

**Lost frames.** The device takes the data out of its buffers when it builds a frame, so a read that fails on the bus would lose it. After a failed read grblHAL writes a single `[0]` byte (COUNT 0) before reading again. This is a repeat request, and the device answers the next read with its last frame again, with the same SEQ and data and MORE updated. If the failed read never reached the device, the frame that comes back is one grblHAL already has: its SEQ equals the last one accepted and the data is discarded. Only a frame read right after a repeat request is checked this way, so a device restart (SEQ reset) loses nothing. grblHAL retries a failed read every 5 ms while the strobe is held, and up to 10 times once it is released.

**Host -> device.** grblHAL writes `[COUNT][data...]`, COUNT 1-31. If the device NACKs (its receive buffer is full), grblHAL retries after 2 ms and drops the output if nothing is accepted for 500 ms.

No I2C traffic runs in interrupt context. The strobe interrupt schedules a foreground read.

### Diagnostics

`$I` reports the plugin and a counters line:

```
[PLUGIN:I2C stream v0.07]
[I2C STREAM:conn,nostrobe,strobes=1,rd=2/1,rderr=0,rdrep=0,rddup=0,wr=13/361,wrnack=0,wrdrop=0,txq=0]
```

These are strobe edges seen, frames/bytes read, read errors, repeat requests sent, repeated frames discarded as duplicates, frames/bytes written, write NACKs, output bytes dropped and bytes waiting to be sent.

### Requirements

* Core with `StreamType_I2C`, accepted by `stream_mpg_register()`, plus the `I2C_STREAM_ENABLE` options in _driver_opts.h_ and the `i2c_stream_init()` call in _plugins_init.h_.
  For now this is the Expatria core fork, branch `expatria-dev`.
* A driver with the core I2C API (`i2c_start()`, `i2c_send()`, `i2c_receive()`) and `hal.irq_claim()` support for `IRQ_I2C_Strobe`.

### Adding it to a driver

Add this repository as a submodule, for example as _i2c_stream/_ in the driver root, then add the plugin to the build. For the RP2040 driver, in _CMakeLists.txt_:

```cmake
include(i2c_stream/CMakeLists.txt)
...
target_link_libraries(grblHAL PRIVATE
 ...
 i2c_stream
)
```

The plugin includes _driver.h_, so it sees the driver and board options.

Tested with the RP2040 driver on a Flexi-HAL 2350 with the Expatria I2C/ESP32 module (Modulus-Firmware s3-bridge, `mini1` profile).
