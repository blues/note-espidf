# ESP-IDF Notecard Component

An ESP-IDF component for integrating Espressif devices with the Blues [Notecard](https://blues.com/products/notecard/).
This component provides a thread-safe interface to the Notecard using the [note-c](https://github.com/blues/note-c) library.

## Installation

```bash
idf.py add-dependency "blues/notecard"
```

## Usage

The component can be used to communicate with the Notecard using I2C or UART.
The GPIO pins can either be set within application code or via `menuconfig`.

### Basic Example

```c
#include "esp_log.h"
#include "notecard.h"

void app_main(void) {
    // Initialize with default I2C configuration
    notecard_config_t config = NOTECARD_I2C_CONFIG_DEFAULT();
    // or with UART
    // notecard_config_t config = NOTECARD_UART_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(notecard_init(&config));

    // Send a request using note-c API
    J *req = NoteNewRequest("hub.set");
    JAddStringToObject(req, "product", CONFIG_NOTEHUB_PRODUCT_UID);
    JAddStringToObject(req, "mode", "continuous");
    if (!NoteRequest(req)) {
        ESP_LOGE("app", "hub.set failed");
    }
}
```

## Using with AI coding agents

[AGENTS.md](AGENTS.md) tells AI coding agents how to use this library: setup,
the common requests, and mistakes to avoid. Agents don't read a dependency's
instruction files on their own, so add this line to your project's `AGENTS.md`:

    Before writing code that uses Notecard, follow @managed_components/blues__notecard/AGENTS.md

`idf.py add-dependency "blues/notecard"` makes the component manager download the
component to `managed_components/blues__notecard` in your project folder, so the
path above is relative to your project root (where `AGENTS.md` lives).

Claude Code loads the file when the session starts. Codex, Cursor and GitHub
Copilot see the line as an instruction to read the file. If your project also
has a `CLAUDE.md`, Claude Code reads it instead of `AGENTS.md`, so make sure it
contains the line `@AGENTS.md`.

For Notecard API docs and request validation, also connect the
[Blues Expert MCP](https://dev.blues.io/tools-and-sdks/generative-ai-tools/blues-expert-mcp/).

## Configuration

The component can be further configured with `menuconfig`.

```bash
idf.py menuconfig
Component config  --->  Notecard Configuration
```

## Thread Safety

The component automatically provides thread-safe access to the Notecard in multi-threaded FreeRTOS applications.
This is specific to the ESP-IDF implementation of `malloc` as referenced in their [documentation](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/system/mem_alloc.html#thread-safety).
The underlying [note-c](https://github.com/blues/note-c) library protects the Notecard from concurrent access using internal mutexes, so no additional locking is required for normal use.

> Note: Due to the nature of the Notecard and the fact that it could be seconds (not milliseconds) to process a request/response, if your application or its sensors have sensitive timing requirements, your timing-sensitive operations should be handled in their own FreeRTOS task(s).

### I2C Bus Sharing

If you have other I2C peripherals on the same bus as the Notecard, register your I2C mutex with `note-c` using `NoteSetFnI2CMutex()` to minimize the time spent under lock.

For your convenience, we have provided a default implementation of I2C mutex APIs to coordinate access (example shown below):

```c
#include "notecard.h"

// Access your I2C peripherals
notecard_i2c_lock();
i2c_master_transmit(my_peripheral_handle, data, len, timeout);
notecard_i2c_unlock();
```

This ensures the `note-c` won't attempt I2C communication while you're accessing your other peripherals.

In order to enable/disable the provided I2C bus mutex (e.g. when using your own mutex), use `menuconfig`:

```
Component config  --->  Notecard Configuration  --->  Default I2C Configuration  --->  [ ] Enable I2C mutex
```

> Note: The I2C mutex is enabled by default.

## Examples

For examples, see the [examples](examples) directory.

Examples are designed to run on:

- [Adafruit ESP32 Feather V2](https://learn.adafruit.com/adafruit-esp32-feather-v2?view=all)
- [Notecard](https://blues.com/products/notecard/)
- [Notecarrier F](https://blues.com/products/notecarrier/notecarrier-f/)

If you wish to use a different ESP32 board (or different ESP32 chip), you will need to adjust the GPIO pins used for the Notecard.
See the [Kconfig](Kconfig) file for the default I2C and UART GPIO pins.

## Documentation

For more information, visit [Blues Developer Documentation](https://dev.blues.io/).
