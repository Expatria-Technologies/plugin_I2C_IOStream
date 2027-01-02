/*
  i2c_stream.c - I2C IOStream plugin, grblHAL as I2C host talking to an I2C device
                 (e.g. a pendant bridge) that raises the I2C strobe (KPSTR)
                 when it has data to be read.

  Part of grblHAL

  Copyright (c) 2026 Expatria Technologies Inc.

  grblHAL is free software: you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation, either version 3 of the License, or
  (at your option) any later version.

  grblHAL is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
  GNU General Public License for more details.

  You should have received a copy of the GNU General Public License
  along with grblHAL. If not, see <http://www.gnu.org/licenses/>.

  Wire protocol (all transfers are at most 32 bytes):

  Device -> host: the device holds the strobe low while it has data waiting.
    The host reads exactly 32 bytes: [hdr][31 data]
      hdr bits 0-4: COUNT of valid data bytes (0-31)
      hdr bit 5:    SEQ, toggled by the device for every new frame
      hdr bit 6:    HALT asserted on the device (informational)
      hdr bit 7:    MORE, further data is waiting after this frame
  Host -> device: the host writes [COUNT][data...], COUNT 1-31.
    A single byte write [0] (COUNT 0) is a repeat request: the device sends
    its last frame again on the next read. The host sends it after a failed
    read, so a frame lost on the bus is not lost. A frame with the same SEQ
    as the last one accepted, read right after a repeat request, is a repeat
    of data already received and is discarded.

  The stream registers as the MPG stream with realtime character switching
  (CMD_MPG_MODE_TOGGLE, 0x8B), so the device can take control on demand.

  There is no polling. Reads are driven by the strobe: its falling edge
  schedules a foreground read, and reading continues frame by frame while
  the device keeps the strobe asserted (or flags MORE). Writes are
  scheduled when output is queued. No I2C traffic runs in the interrupt.

  Writes use the driver's non-blocking (DMA) i2c_send() when it can report
  whether the write was acknowledged (I2C_TX_RESULT, see the driver's i2c.h).
  A frame stays in the output buffer until the device has acknowledged it,
  so a NACKed write is sent again. Other drivers use blocking writes.
*/

#include "driver.h"

#if I2C_STREAM_ENABLE

#if !I2C_STROBE_ENABLE
#error "I2C stream requires I2C_STROBE_ENABLE, the device signals pending data on the I2C strobe (KPSTR)!"
#endif

#include <string.h>

#if defined(__has_include)
#if __has_include("i2c.h")
#include "i2c.h"
#endif
#endif

#if defined(I2C_TX_RESULT) && !defined(I2C_STREAM_TX_BLOCKING)
#define I2C_STREAM_TX_DMA 1
#else
#define I2C_STREAM_TX_DMA 0
#endif

#include "grbl/hal.h"
#include "grbl/task.h"
#include "grbl/report.h"
#include "grbl/protocol.h"
#include "grbl/state_machine.h"

#ifndef I2C_STREAM_ADDRESS
#define I2C_STREAM_ADDRESS 0x4A
#endif

#define I2C_STREAM_VERSION          "0.07-log"

#define I2C_STREAM_FRAME_SIZE       32
#define I2C_STREAM_MAX_DATA         (I2C_STREAM_FRAME_SIZE - 1)
#define I2C_STREAM_HDR_COUNT        0x1F
#define I2C_STREAM_HDR_SEQ          0x20
#define I2C_STREAM_HDR_HALT         0x40
#define I2C_STREAM_HDR_MORE         0x80

#define I2C_STREAM_NACK_RETRY_MS    2       // retry a write the device NACKed (its receive buffer was full)
#define I2C_STREAM_TX_TIMEOUT_MS    500     // drop output after this long without a successful write
#define I2C_STREAM_RD_RETRY_MS      5       // retry a failed read while the strobe is still asserted
#define I2C_STREAM_RD_RETRIES       10      // retries of a failed read after the strobe is released (lost frame)

static stream_rx_buffer_t rxbuf = {0};
static stream_tx_buffer_t txbuf = {0};

static volatile bool strobe_asserted = false;
static volatile bool read_scheduled = false;
static bool active = false, strobe_in_use = false;  // Init result, reported by $I.
static bool rx_disabled = false, rx_blocked = false, write_scheduled = false, connected = false, busy = false;
static uint32_t last_tx_ok = 0;
static bool rd_repeat = false;              // Last read failed, ask the device for that frame again.
static uint_fast8_t rd_retries = 0;

typedef enum {
    Write_OK = 0,       // Frame sent (or started), or nothing to send.
    Write_Nack,         // Device did not accept the frame, retry later.
    Write_Pending       // Previous non-blocking write still on the bus.
} write_status_t;

#if I2C_STREAM_TX_DMA
// The frame currently on the bus: txbuf.tail moves past it once acknowledged.
static struct {
    bool active;
    uint_fast16_t start, end;
    uint_fast8_t count;
} wr_pending = {0};
#endif

// Diagnostics, shown by $I.
static struct {
    uint32_t strobes, frames_rd, bytes_rd, rd_errors, rd_repeats, rd_dups, frames_wr, bytes_wr, wr_nacks, wr_drops;
} stats = {0};

static enqueue_realtime_command_ptr enqueue_realtime_command = protocol_enqueue_realtime_command;
static on_report_options_ptr on_report_options;

static void read_task (void *data);
static void write_task (void *data);

static void schedule_read (void)
{
    if(!read_scheduled) {
        read_scheduled = true;
        task_add_immediate(read_task, NULL);
    }
}

static void schedule_write (void)
{
    if(!write_scheduled) {
        write_scheduled = true;
        task_add_immediate(write_task, NULL);
    }
}

// ---- TEST BUILD ONLY: log refused lines on the PC (USB) stream ----
//
// Each time grblHAL answers the device with "error:", these [MSG:I2C ...] lines are written:
// - "read": the last characters the core took from the input buffer, {CAN} is a jog cancel;
// - "frame": the last frames as they came over the bus, oldest first, with time, machine state
//   and header. All bytes are shown, also those after COUNT, except zeros at the end.

#define LOG_FRAMES  8
#define LOG_CHARS   96

typedef struct {
    uint32_t ms;
    sys_state_t state;
    bool ok, used;
    uint8_t data[I2C_STREAM_FRAME_SIZE];
} log_frame_t;

typedef struct {
    log_frame_t frame[LOG_FRAMES];
    uint_fast8_t next_frame;
    uint8_t chars[LOG_CHARS];
    uint_fast8_t next_char;
} log_t;

static log_t rec = {0}, shown;      // shown: copy taken when the line was refused
static struct {
    bool active, want_code;
    uint_fast8_t step;
    uint32_t ms, number, skipped;
    sys_state_t state;
    char code[8];
} refused = {0};

static void log_frame (const uint8_t *data, bool ok)
{
    log_frame_t *f = &rec.frame[rec.next_frame];

    f->ms = hal.get_elapsed_ticks();
    f->state = state_get();
    f->ok = ok;
    f->used = true;
    memcpy(f->data, data, I2C_STREAM_FRAME_SIZE);
    rec.next_frame = (rec.next_frame + 1) % LOG_FRAMES;
}

static void log_char (uint8_t c)
{
    rec.chars[rec.next_char] = c;
    rec.next_char = (rec.next_char + 1) % LOG_CHARS;
}

static char *log_hex (char *s, uint8_t c)
{
    static const char hex[] = "0123456789ABCDEF";

    *s++ = hex[c >> 4];
    *s++ = hex[c & 0x0F];

    return s;
}

static char *log_text (char *s, uint8_t c)
{
    if(c >= ' ' && c < 0x7F && c != '{' && c != '}' && c != '[' && c != ']')
        *s++ = c;
    else {
        *s++ = '{';
        if(c == ASCII_LF || c == ASCII_CR) {
            *s++ = c == ASCII_LF ? 'L' : 'C';
            *s++ = c == ASCII_LF ? 'F' : 'R';
        } else if(c == ASCII_CAN) {
            *s++ = 'C'; *s++ = 'A'; *s++ = 'N';
        } else
            s = log_hex(s, c);
        *s++ = '}';
    }

    return s;
}

static char *log_str (char *s, const char *t)
{
    while(*t)
        *s++ = *t++;

    return s;
}

static const char *log_state (sys_state_t state)
{
    return state == STATE_IDLE ? "Idle" :
            state == STATE_JOG ? "Jog" :
             state == STATE_CYCLE ? "Run" :
              state == STATE_HOLD ? "Hold" :
               state == STATE_TOOL_CHANGE ? "Tool" :
                state == STATE_ALARM ? "Alarm" : "other";
}

// Writes one line per run, in order not to hold up the stream.
static void log_task (void *data)
{
    static char buf[LOG_CHARS * 5 + 80];

    const io_stream_t *pc = stream_get_base();
    char *s = log_str(buf, "[MSG:I2C ");
    uint_fast8_t idx;
    bool print = true;

    if(refused.step == 0) {
        s = log_str(s, "refused #");
        s = log_str(s, uitoa(refused.number));
        s = log_str(s, " error:");
        s = log_str(s, refused.code);
        s = log_str(s, " at ");
        s = log_str(s, uitoa(refused.ms));
        s = log_str(s, " ms, state ");
        s = log_str(s, log_state(refused.state));
        s = log_str(s, sys.mpg_mode ? ", MPG on" : ", MPG off");
        s = log_str(s, ", bus errors ");
        s = log_str(s, uitoa(stats.rd_errors));
        s = log_str(s, ", not logged ");
        s = log_str(s, uitoa(refused.skipped));
    } else if(refused.step == 1) {
        s = log_str(s, "read ");
        for(idx = 0; idx < LOG_CHARS; idx++) {
            uint8_t c = shown.chars[(shown.next_char + idx) % LOG_CHARS];
            if(c)
                s = log_text(s, c);
        }
    } else {
        log_frame_t *f = &shown.frame[(shown.next_frame + refused.step - 2) % LOG_FRAMES];
        if((print = f->used)) {
            uint_fast8_t len = I2C_STREAM_FRAME_SIZE;
            while(len > 1 && f->data[len - 1] == 0)
                len--;
            s = log_str(s, "frame ");
            s = log_str(s, uitoa(f->ms));
            *s++ = ' ';
            s = log_str(s, log_state(f->state));
            s = log_str(s, f->ok ? " hdr " : " FAILED hdr ");
            s = log_hex(s, f->data[0]);
            s = log_str(s, " count ");
            s = log_str(s, uitoa(f->data[0] & I2C_STREAM_HDR_COUNT));
            *s++ = ' ';
            for(idx = 1; idx < len; idx++)
                s = log_text(s, f->data[idx]);
        }
    }

    if(print && pc) {
        s = log_str(s, "]" ASCII_EOL);
        *s = '\0';
        pc->write(buf);
    }

    if(++refused.step < LOG_FRAMES + 2)
        task_add_immediate(log_task, NULL);
    else
        refused.active = false;
}

// Called for all output to the device. The code is in the same string or in the next one.
static void log_output (const char *s)
{
    if(!strncmp(s, "error:", 6)) {
        if(refused.active) {
            refused.skipped++;
            return;
        }
        refused.active = refused.want_code = true;
        refused.step = 0;
        refused.number++;
        refused.ms = hal.get_elapsed_ticks();
        refused.state = state_get();
        memcpy(&shown, &rec, sizeof(log_t));
        s += 6;
    }

    if(refused.want_code && *s >= '0' && *s <= '9') {
        uint_fast8_t n = 0;
        while(n < sizeof(refused.code) - 1 && s[n] >= '0' && s[n] <= '9') {
            refused.code[n] = s[n];
            n++;
        }
        refused.code[n] = '\0';
        refused.want_code = false;
        task_add_immediate(log_task, NULL);
    }
}

// ---- Receive (device -> host) ----

static uint16_t i2cRxCount (void)
{
    uint_fast16_t head = rxbuf.head, tail = rxbuf.tail;

    return BUFCOUNT(head, tail, RX_BUFFER_SIZE);
}

static uint16_t i2cRxFree (void)
{
    return (RX_BUFFER_SIZE - 1) - i2cRxCount();
}

static int32_t i2cGetC (void)
{
    uint_fast16_t tail = rxbuf.tail;

    if(tail == rxbuf.head)
        return SERIAL_NO_DATA;

    int32_t data = (int32_t)rxbuf.data[tail];
    rxbuf.tail = BUFNEXT(tail, rxbuf);
    log_char((uint8_t)data);

    // A read was held back for lack of room and the device is still waiting.
    if(rx_blocked && (strobe_asserted || rd_repeat) && i2cRxFree() >= I2C_STREAM_MAX_DATA) {
        rx_blocked = false;
        schedule_read();
    }

    return data;
}

static void i2cRxFlush (void)
{
    rxbuf.tail = rxbuf.head;
    rxbuf.overflow = false;
}

static void i2cRxCancel (void)
{
    rxbuf.overflow = false;
    rxbuf.tail = rxbuf.head;
    rxbuf.data[rxbuf.head] = ASCII_CAN;
    rxbuf.head = BUFNEXT(rxbuf.head, rxbuf);
}

static bool i2cSuspendInput (bool suspend)
{
    return stream_rx_suspend(&rxbuf, suspend);
}

static bool i2cDisableRx (bool disable)
{
    if((rx_disabled = disable) == false && (strobe_asserted || rd_repeat))
        schedule_read();

    return true;
}

static bool i2cEnqueueRtCommand (uint8_t c)
{
    return enqueue_realtime_command(c);
}

static enqueue_realtime_command_ptr i2cSetRtHandler (enqueue_realtime_command_ptr handler)
{
    enqueue_realtime_command_ptr prev = enqueue_realtime_command;

    if(handler)
        enqueue_realtime_command = handler;

    return prev;
}

// The MPG stream handler passes these directly to the core, which is not enough during a tool change.
// Returns true if the character has been handled.
static bool rx_tool_change (uint8_t c)
{
    switch(c) {

        case CMD_CYCLE_START:
        case CMD_CYCLE_START_LEGACY:
            // Goes via the handler of the active stream, as from the keypad plugin: the tool change code
            // traps cycle start there in order to complete the tool change before the job is resumed.
            // Not while jogging, the tool change would then be completed from a moving position.
            if(state_get() != STATE_JOG)
                grbl.enqueue_realtime_command(c);
            return true;

        case CMD_JOG_CANCEL:
            // The core handler flushes the input buffer of the active stream, before the sender has
            // acknowledged the tool change that holds the next lines of the job. Only stop the motion.
            // In MPG mode the input buffer is our own.
            if(gc_state.flags.tool_change && !sys.mpg_mode) {
                sys.flags.allow_pending_jog = Off;
                if(state_get() == STATE_JOG)
                    system_set_exec_state_flag(EXEC_MOTION_CANCEL);
                if(grbl.on_jog_cancel)
                    grbl.on_jog_cancel(state_get());
                return true;
            }
            break;
    }

    return false;
}

static void rx_add (uint8_t c)
{
    if(!rx_tool_change(c) && !enqueue_realtime_command(c)) {
        uint_fast16_t next_head = BUFNEXT(rxbuf.head, rxbuf);
        if(next_head == rxbuf.tail)
            rxbuf.overflow = true;
        else {
            rxbuf.data[rxbuf.head] = c;
            rxbuf.head = next_head;
        }
    }
}

// Read one frame, returns false on bus error. *more is set when the device flags more data.
static bool read_frame (bool *more)
{
    static uint8_t last_seq = 0xFF;         // SEQ of the last frame accepted, none yet.

    uint8_t frame[I2C_STREAM_FRAME_SIZE];
    bool repeated = false;

    *more = false;

    if(rd_repeat) {
        static const uint8_t repeat_request = 0;
        if(!i2c_send(I2C_STREAM_ADDRESS, (uint8_t *)&repeat_request, 1, true)) {
            stats.rd_errors++;
            connected = false;
            return false;
        }
        stats.rd_repeats++;
        rd_repeat = false;
        repeated = true;
    }

    if(!i2c_receive(I2C_STREAM_ADDRESS, frame, sizeof(frame), true)) {
        stats.rd_errors++;
        memset(frame, 0, sizeof(frame));
        log_frame(frame, false);
        connected = false;
        rd_repeat = true;
        return false;
    }

    connected = true;
    log_frame(frame, true);

    uint_fast8_t count = frame[0] & I2C_STREAM_HDR_COUNT, idx;
    bool has_data = count > 0;
    uint8_t seq = frame[0] & I2C_STREAM_HDR_SEQ;

    if(count > I2C_STREAM_MAX_DATA)
        count = I2C_STREAM_MAX_DATA;

    stats.frames_rd++;

    if(repeated && seq == last_seq) {       // Repeat of a frame already received (the failed read never reached
        stats.rd_dups++;                    // the device), its data is discarded. Only a repeated frame can be
        count = 0;                          // a duplicate, so a device restart (SEQ reset) loses nothing.
    } else
        last_seq = seq;

    stats.bytes_rd += count;

    for(idx = 1; idx <= count; idx++)
        rx_add(frame[idx]);

    *more = !!(frame[0] & I2C_STREAM_HDR_MORE) && has_data;

    return true;
}

// ---- Transmit (host -> device) ----

static uint16_t i2cTxCount (void)
{
    uint_fast16_t head = txbuf.head, tail = txbuf.tail;

    return BUFCOUNT(head, tail, TX_BUFFER_SIZE);
}

static void i2cTxFlush (void)
{
    txbuf.tail = txbuf.head;
}

static bool i2cPutC (const uint8_t c)
{
    uint_fast16_t next_head = BUFNEXT(txbuf.head, txbuf);

    static bool blocking = false;

    while(txbuf.tail == next_head) {        // Buffer full, block until space is available...
        // ...unless nobody is listening, or we are called from within an I2C transfer or
        // from a task run by an outer blocking wait: waiting there would recurse without bound.
        if(!connected || busy || blocking)
            return false;
        write_task(NULL);                   // Flush a frame now.
        if(txbuf.tail == next_head) {
            blocking = true;
            bool ok = hal.stream_blocking_callback();
            blocking = false;
            if(!ok)
                return false;
        }
    }

    if(txbuf.tail == txbuf.head)            // Restart the no-ACK timeout when output starts.
        last_tx_ok = hal.get_elapsed_ticks();

    txbuf.data[txbuf.head] = c;
    txbuf.head = next_head;

    schedule_write();

    return true;
}

static void i2cWriteS (const char *s)
{
    uint8_t c, *ptr = (uint8_t *)s;

    log_output(s);

    while((c = *ptr++) != '\0')
        i2cPutC(c);
}

static void i2cWrite (const uint8_t *s, uint16_t length)
{
    uint8_t *ptr = (uint8_t *)s;

    while(length--)
        i2cPutC(*ptr++);
}

// Device did not accept a frame (NACK, receive buffer full): keep the data and retry
// shortly, unless it has not accepted anything for a while or is already known to be absent.
static void write_failed (void)
{
    stats.wr_nacks++;
    if(!connected || hal.get_elapsed_ticks() - last_tx_ok > I2C_STREAM_TX_TIMEOUT_MS) {
        stats.wr_drops += BUFCOUNT(txbuf.head, txbuf.tail, TX_BUFFER_SIZE);
        txbuf.tail = txbuf.head;
        connected = false;
    }
}

static void write_acked (uint_fast16_t start, uint_fast16_t end, uint_fast8_t count)
{
    if(txbuf.tail == start)                 // Not flushed meanwhile.
        txbuf.tail = end;
    stats.frames_wr++;
    stats.bytes_wr += count;
    last_tx_ok = hal.get_elapsed_ticks();
    connected = true;
}

// Write one frame of pending output.
static write_status_t write_frame (void)
{
#if I2C_STREAM_TX_DMA
    if(wr_pending.active) {
        switch(i2c_tx_result()) {

            case I2C_TxResult_Pending:
                return Write_Pending;

            case I2C_TxResult_OK:
                wr_pending.active = false;
                write_acked(wr_pending.start, wr_pending.end, wr_pending.count);
                break;

            default:
                wr_pending.active = false;
                write_failed();
                return Write_Nack;
        }
    }
#endif

    uint8_t frame[I2C_STREAM_FRAME_SIZE];
    uint_fast16_t start = txbuf.tail, tail = start;
    uint_fast8_t count = 0;

    while(count < I2C_STREAM_MAX_DATA && tail != txbuf.head) {
        frame[++count] = txbuf.data[tail];
        tail = BUFNEXT(tail, txbuf);
    }

    if(count == 0)
        return Write_OK;

    frame[0] = count;

#if I2C_STREAM_TX_DMA
    // The driver copies the frame, the data stays in txbuf until acknowledged.
    if(!i2c_send(I2C_STREAM_ADDRESS, frame, count + 1, false)) {
        write_failed();
        return Write_Nack;
    }

    wr_pending.start = start;
    wr_pending.end = tail;
    wr_pending.count = count;
    wr_pending.active = true;
#else
    if(!i2c_send(I2C_STREAM_ADDRESS, frame, count + 1, true)) {
        write_failed();
        return Write_Nack;
    }

    write_acked(start, tail, count);
#endif

    return Write_OK;
}

static inline bool write_in_progress (void)
{
#if I2C_STREAM_TX_DMA
    return wr_pending.active;
#else
    return false;
#endif
}

// ---- Foreground tasks ----

// Writes one frame per run and reschedules itself while output is pending.
static void write_task (void *data)
{
    write_scheduled = false;

    if(txbuf.tail == txbuf.head && !write_in_progress())
        return;

    if(busy) {                              // Re-entered during a blocking read, try again later.
        schedule_write();
        return;
    }

    busy = true;
    write_status_t status = write_frame();
    busy = false;

    if(status == Write_Pending || write_in_progress())
        schedule_write();                   // Collect the result of the write on the bus.
    else if(txbuf.tail != txbuf.head) {
        if(status == Write_OK)
            schedule_write();
        else if(!write_scheduled) {         // NACK: device receive buffer full, retry shortly.
            write_scheduled = true;
            task_add_delayed(write_task, NULL, I2C_STREAM_NACK_RETRY_MS);
        }
    }
}

// Reads one frame per run and reschedules itself while the device has more.
static void read_task (void *data)
{
    read_scheduled = false;

    if(rx_disabled)
        return;

    if(busy) {                              // Re-entered from a blocking write, try again later.
        schedule_read();
        return;
    }

    // No room for a full frame: leave the data in the device (strobe stays asserted)
    // and resume from i2cGetC() once the buffer has drained.
    if(i2cRxFree() < I2C_STREAM_MAX_DATA) {
        rx_blocked = true;
        return;
    }

    bool more;

    busy = true;
    bool ok = read_frame(&more);
    busy = false;

    if(ok) {
        rd_retries = 0;
        if(more || strobe_asserted)
            schedule_read();
    } else if((strobe_asserted || rd_retries++ < I2C_STREAM_RD_RETRIES) && !read_scheduled) {
        // Retry the failed read shortly: the strobe is level-held so no new edge will come, and
        // if the device released it the lost frame is still to be fetched with a repeat request.
        read_scheduled = true;
        task_add_delayed(read_task, NULL, I2C_STREAM_RD_RETRY_MS);
    }
}

ISR_CODE static bool ISR_FUNC(i2c_strobe_handler)(uint_fast8_t id, bool asserted)
{
    if((strobe_asserted = asserted)) {
        stats.strobes++;
        schedule_read();
    }

    return true;
}

static bool i2cIsConnected (void)
{
    return connected;
}

static void onReportOptions (bool newopt)
{
    on_report_options(newopt);

    if(!newopt) {
        report_plugin("I2C stream", active ? I2C_STREAM_VERSION : (strobe_in_use ? I2C_STREAM_VERSION " (strobe in use)" : I2C_STREAM_VERSION " (not started)"));

        if(!active)
            return;

        hal.stream.write("[I2C STREAM:");
        hal.stream.write(connected ? "conn" : "noconn");
        hal.stream.write(strobe_asserted ? ",strobe" : ",nostrobe");
        hal.stream.write(",strobes="); hal.stream.write(uitoa(stats.strobes));
        hal.stream.write(",rd="); hal.stream.write(uitoa(stats.frames_rd));
        hal.stream.write("/"); hal.stream.write(uitoa(stats.bytes_rd));
        hal.stream.write(",rderr="); hal.stream.write(uitoa(stats.rd_errors));
        hal.stream.write(",rdrep="); hal.stream.write(uitoa(stats.rd_repeats));
        hal.stream.write(",rddup="); hal.stream.write(uitoa(stats.rd_dups));
        hal.stream.write(",wr="); hal.stream.write(uitoa(stats.frames_wr));
        hal.stream.write("/"); hal.stream.write(uitoa(stats.bytes_wr));
        hal.stream.write(",wrnack="); hal.stream.write(uitoa(stats.wr_nacks));
        hal.stream.write(",wrdrop="); hal.stream.write(uitoa(stats.wr_drops));
        hal.stream.write(",txq="); hal.stream.write(uitoa(i2cTxCount()));
        hal.stream.write("]" ASCII_EOL);
    }
}

bool i2c_stream_init (void)
{
    static const io_stream_t stream = {
        .type = StreamType_I2C,
        .instance = 0,
        .is_connected = i2cIsConnected,
        .read = i2cGetC,
        .write = i2cWriteS,
        .write_n = i2cWrite,
        .write_char = i2cPutC,
        .enqueue_rt_command = i2cEnqueueRtCommand,
        .get_rx_buffer_free = i2cRxFree,
        .get_rx_buffer_count = i2cRxCount,
        .get_tx_buffer_count = i2cTxCount,
        .reset_read_buffer = i2cRxFlush,
        .cancel_read_buffer = i2cRxCancel,
        .reset_write_buffer = i2cTxFlush,
        .suspend_read = i2cSuspendInput,
        .disable_rx = i2cDisableRx,
        .set_enqueue_rt_handler = i2cSetRtHandler
    };

    on_report_options = grbl.on_report_options;
    grbl.on_report_options = onReportOptions;

    if(!i2c_start().ok)
        return false;

    // Another plugin, e.g. the I2C keypad when it answered at boot, may own the strobe.
    // Both can be built in, the device found at boot is the one that runs.
    if(!(hal.irq_claim && hal.irq_claim(IRQ_I2C_Strobe, 0, i2c_strobe_handler))) {
        strobe_in_use = true;
        return false;
    }

    active = true;

    last_tx_ok = hal.get_elapsed_ticks();

    // The device may be powered later (pendant bridge), so register even if it does not answer now.
    hal.driver_cap.mpg_mode = stream_mpg_register(&stream, false, stream_mpg_check_enable);

    // Probe with a whole frame, after registering so that any data in it is routed to the MPG stream.
    // A short read would leave the rest of the frame in the device's FIFO. MORE chains further frames,
    // the strobe may already have been asserted before the IRQ was claimed.
    bool more;
    if((connected = read_frame(&more)) && more)
        schedule_read();

    rd_repeat = false;                      // Nothing to recover if the device did not answer the probe.

    return hal.driver_cap.mpg_mode;
}

#endif // I2C_STREAM_ENABLE
