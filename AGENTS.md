# AGENTS.md

Guidance for AI coding agents writing ESP-IDF firmware that uses this
component to talk to a Blues Notecard. To change the component itself, see
[Working on this repository](#working-on-this-repository).

- Component: `blues/notecard`, included with `#include "notecard.h"`, which
  also provides the [note-c](https://github.com/blues/note-c) API.
- Prefer retrieval to memory. Take every request, argument and response field
  name from the Notecard API reference or the Blues Expert MCP below, never
  from training data.

## Install

```bash
idf.py add-dependency "blues/notecard"
```

The component manager downloads it to `managed_components/blues__notecard`.
It needs ESP-IDF 5.5.1 or later and supports esp32, esp32s2, esp32s3, esp32c3,
esp32c6 and esp32h2.

Set the ProductUID with `CONFIG_NOTEHUB_PRODUCT_UID` in `sdkconfig.defaults`
(or `idf.py menuconfig`, under Component config > Notecard Configuration).
Ask the user for the value. Pins, I2C address, baud rate and logging are
`CONFIG_NOTECARD_*` symbols in the same menu.

## Initialize

Call `notecard_init()` once, before any request, and check for `ESP_OK`. It
sets up the bus and registers note-c's memory, timing, mutex and logging
hooks. The `*_CONFIG_DEFAULT()` macros take their values from Kconfig, whose
default pins (I2C SDA 22 and SCL 20, UART TX 8 and RX 7) suit the Adafruit
ESP32 Feather V2. On any other board, set its pins in Kconfig or in the fields
of `notecard_config_t` before `notecard_init()`: the defaults aren't valid
pins on every chip, such as the ESP32-C3.

```c
#include "esp_err.h"
#include "notecard.h"

void app_main(void)
{
    // I2C, address 0x17
    notecard_config_t config = NOTECARD_I2C_CONFIG_DEFAULT();
    // config.i2c.sda_pin = <your board's SDA pin>;
    // config.i2c.scl_pin = <your board's SCL pin>;

    // Serial: Notecard's main UART, fixed at 9600
    // notecard_config_t config = NOTECARD_UART_CONFIG_DEFAULT();
    // config.uart.tx_pin = <your board's TX pin>;
    // config.uart.rx_pin = <your board's RX pin>;

    ESP_ERROR_CHECK(notecard_init(&config));
}
```

## Requests and commands

- `NoteNewRequest("name")` builds a `req`. Notecard always answers it. Send it
  with `NoteRequestResponse(req)` to read the reply, or `NoteRequest(req)`
  when success or failure is all you need.
- `NoteNewCommand("name")` builds a `cmd`. Notecard sends no reply, by design,
  so nothing reports whether it took effect. Send it with `NoteRequest(cmd)`,
  which can return `true` even when sending failed, and use a `cmd` only when
  no one needs the result.
- Add arguments with `JAddStringToObject()`, `JAddNumberToObject()`,
  `JAddBoolToObject()` and `JAddObjectToObject()`.
- Both send calls free the request. Never use or free it afterwards.
- `NoteRequest()` returns `false` if allocation fails or the reply has an
  `err` field. Check a reply from `NoteRequestResponse()` with
  `NoteResponseError(rsp)`, which is also `true` for `NULL`, then free it with
  `NoteDeleteResponse(rsp)`.

## Common calls

Point Notecard at a Notehub project and set how often it syncs (`hub.set`):

```c
J *req = NoteNewRequest("hub.set");
if (req != NULL) {
    JAddStringToObject(req, "product", CONFIG_NOTEHUB_PRODUCT_UID);
    JAddStringToObject(req, "mode", "periodic");
    JAddNumberToObject(req, "outbound", 60); // minutes between uploads
    NoteRequest(req);
}
```

Data sent to/from Notecard and Notehub are sent in the form of Notes (JSON
events queued in a Notefile and synced between Notecard and Notehub). First
define the Notefile with a template (`note.template`), once at startup. Its body
gives each field's type with a constant from `note.h`, such as `TFLOAT32`,
`TINT32`, `TBOOL` or `TSTRINGV`; see
[Working with Note Templates](https://dev.blues.io/notecard/notecard-walkthrough/low-bandwidth-design.md#working-with-note-templates).
Templated Notes take less memory and data, and a Notefile without a template
holds at most 100 unsynced Notes.

```c
J *tpl = NoteNewRequest("note.template");
if (tpl != NULL) {
    JAddStringToObject(tpl, "file", "sensors.qo");
    J *body = JAddObjectToObject(tpl, "body");
    if (body != NULL) {
        JAddNumberToObject(body, "temp", TFLOAT32);
        NoteRequest(tpl);
    } else {
        JDelete(tpl); // without a body, note.template clears the template
    }
}
```

Then add each Note (`note.add`), with a body that matches the template:

```c
J *req = NoteNewRequest("note.add");
if (req != NULL) {
    JAddStringToObject(req, "file", "sensors.qo");
    J *body = JAddObjectToObject(req, "body");
    if (body != NULL) {
        JAddNumberToObject(body, "temp", 21.5);
    }
    NoteRequest(req);
}
```

Read a value from a reply (`card.temp`):

```c
J *rsp = NoteRequestResponse(NoteNewRequest("card.temp"));
if (!NoteResponseError(rsp)) {
    double celsius = JGetNumber(rsp, "value");
}
NoteDeleteResponse(rsp);
```

## Don't

- Don't invent requests, arguments or response fields. If `api_docs` or the
  Notecard API reference doesn't list a name, it doesn't exist.
- Don't make up a ProductUID or repeat one through the code. Set
  `CONFIG_NOTEHUB_PRODUCT_UID` once and ask the user for the value.
- Don't call `NoteSetFn*()` (`NoteSetFnDefault()`, `NoteSetFnI2C()`,
  `NoteSetFnSerial()` and the rest). `notecard_init()` registers them, and
  your call replaces its hooks.
- Don't call `NoteSuspendTransactionDebug()`, `NoteResumeTransactionDebug()`
  or `NoteTurboIO()`. They are deprecated.
- Don't add `"sync": true` to every Note outside a demo. Each one requests an
  immediate sync; let `hub.set` set the upload interval.
- Don't use `env.set`; it is deprecated. Set environment variables in Notehub,
  or use `env.default` for a default value.

## Notecard API

Notecard requests change with Notecard firmware. Look up each one you use:

- Blues Expert MCP, `https://mcp.blues.io/expert/mcp` (no sign-in): read a
  request's arguments with `api_docs`, and check every request you write with
  `api_validate` before you put it in code.
- [Notecard API reference](https://dev.blues.io/api-reference/notecard-api.md),
  with one page per category, such as `card`, `hub` and `note`.

## Docs and tools

- Library guide: <https://dev.blues.io/tools-and-sdks/firmware-libraries/esp-idf-library.md>.
  Any dev.blues.io page has a markdown twin: append `.md` to its URL.
- Where sources disagree, `notecard.h` decides this component's API and
  `Kconfig` its configuration symbols; the Notecard API reference decides
  request names and arguments.

## Working on this repository

Only when changing this component's own source, examples or CI:

- Build an example with `idf.py build` in `examples/basic_usage_i2c` or
  `examples/basic_usage_uart`, and check packaging with
  `compote component pack --name notecard`, as the
  [CI workflows](https://github.com/blues/note-espidf/tree/main/.github/workflows) do.
- `note-c` is a git submodule. Fix note-c upstream, not here.
