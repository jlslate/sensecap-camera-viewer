"""
Adds double-buffering support to the GFX Library for Arduino RGB panel driver.

Upstream Arduino_ESP32RGBPanel hard-codes `.num_fbs = 1` and exposes only a
single `getFrameBuffer()`. This firmware needs two driver-owned buffers plus a
way to hand one to the DMA scanout, so it can compose a frame off-screen and
flip, rather than memcpy-ing into the buffer the panel is actively scanning
out (that race is invisible on solid colors and catastrophic on photos — see
the double-buffering comment in src/main.cpp).

That patch used to be applied by hand to .pio/libdeps/, which meant it was
destroyed by any clean and absent from every fresh clone. This script
reapplies it at build time instead. It is idempotent, and it fails the build
loudly rather than silently producing a single-buffered binary.

Keep `lib_deps` pinned to the EXACT library version this was written against
(1.6.7) — a caret range would let the upstream source drift out from under
these string matches.
"""
Import("env")  # noqa: F821

import os
import sys

EXPECTED_VERSION = "1.6.7"
LIB_DIR_NAME = "GFX Library for Arduino"

HEADER_ANCHOR = "  uint16_t *getFrameBuffer(int16_t w, int16_t h);"
HEADER_ADDITION = """
  // --- double-buffering (added by tools/patch_gfx_double_buffer.py) ---
  // Retrieves both driver-owned framebuffers, creating the panel on first
  // call. Only meaningful on Arduino core 3.x, where esp_lcd owns the
  // buffers; returns false on the legacy single-fb code path below.
  bool getFrameBuffers(int16_t w, int16_t h, uint16_t **fb0, uint16_t **fb1);

  // Hands one of those buffers to the panel for scanout. Passing a pointer
  // that matches an allocated framebuffer makes esp_lcd switch to it rather
  // than copy into it, which is the whole point of the exercise.
  bool presentBuffer(uint16_t *fb, int16_t w, int16_t h);"""

CPP_ANCHOR = "#endif // #if defined(ESP32) && (CONFIG_IDF_TARGET_ESP32S3)"
CPP_ADDITION = '''
// --- double-buffering (added by tools/patch_gfx_double_buffer.py) ---
bool Arduino_ESP32RGBPanel::getFrameBuffers(int16_t w, int16_t h, uint16_t **fb0, uint16_t **fb1)
{
#if (!defined(ESP_ARDUINO_VERSION_MAJOR)) || (ESP_ARDUINO_VERSION_MAJOR < 3)
  // Legacy path reaches into esp_rgb_panel_t for a single fb; no second
  // buffer exists to hand back.
  (void)w; (void)h; (void)fb0; (void)fb1;
  return false;
#else
  if (!_panel_handle)
  {
    // Creates and initialises the panel as a side effect; aborts internally
    // via ESP_ERROR_CHECK if the hardware setup fails.
    if (!getFrameBuffer(w, h))
    {
      return false;
    }
  }
  void *b0 = nullptr;
  void *b1 = nullptr;
  if (esp_lcd_rgb_panel_get_frame_buffer(_panel_handle, 2, &b0, &b1) != ESP_OK)
  {
    return false;
  }
  *fb0 = (uint16_t *)b0;
  *fb1 = (uint16_t *)b1;
  return (b0 != nullptr) && (b1 != nullptr);
#endif
}

bool Arduino_ESP32RGBPanel::presentBuffer(uint16_t *fb, int16_t w, int16_t h)
{
  if ((_panel_handle == NULL) || (fb == nullptr))
  {
    return false;
  }
  return esp_lcd_panel_draw_bitmap(_panel_handle, 0, 0, w, h, fb) == ESP_OK;
}

'''

# Second, independent step: a way to re-sync the panel's DMA scanout. Flash
# writes (NVS saves, OTA) stall the PSRAM reads scanout depends on, and the
# panel can come back shifted, with part of the image wrapped to the other
# side, until the DMA is restarted. ESP-IDF's CONFIG_LCD_RGB_RESTART_IN_VSYNC
# would do that automatically but is off in the prebuilt Arduino libs, and
# _panel_handle is private, so the firmware needs this method to do it.
# Applied separately from the double-buffering patch above so libdeps that
# already carry that patch still pick this one up.
RESTART_HEADER_ANCHOR = "  bool presentBuffer(uint16_t *fb, int16_t w, int16_t h);"
RESTART_HEADER_ADDITION = """

  // --- scanout re-sync (added by tools/patch_gfx_double_buffer.py) ---
  // Restarts the panel's DMA at the next VSYNC, fixing a horizontally
  // shifted/wrapped picture. Harmless when already in sync.
  bool restartScanout();"""

RESTART_CPP_ADDITION = '''
// --- scanout re-sync (added by tools/patch_gfx_double_buffer.py) ---
bool Arduino_ESP32RGBPanel::restartScanout()
{
  if (_panel_handle == NULL)
  {
    return false;
  }
  return esp_lcd_rgb_panel_restart(_panel_handle) == ESP_OK;
}

'''


def fail(message):
    sys.stderr.write("\n[patch_gfx] %s\n" % message)
    env.Exit(1)  # noqa: F821


def read(path):
    with open(path, "r", encoding="utf-8", errors="surrogateescape") as handle:
        return handle.read()


def write(path, text):
    with open(path, "w", encoding="utf-8", errors="surrogateescape") as handle:
        handle.write(text)


def patch():
    lib_root = os.path.join(
        env.subst("$PROJECT_LIBDEPS_DIR"), env.subst("$PIOENV"), LIB_DIR_NAME  # noqa: F821
    )
    if not os.path.isdir(lib_root):
        fail(
            "'%s' not found under %s — the dependency has not been installed yet."
            % (LIB_DIR_NAME, env.subst("$PROJECT_LIBDEPS_DIR"))  # noqa: F821
        )

    props = os.path.join(lib_root, "library.properties")
    if os.path.isfile(props):
        for line in read(props).splitlines():
            if line.startswith("version="):
                found = line.split("=", 1)[1].strip()
                if found != EXPECTED_VERSION:
                    fail(
                        "expected GFX library %s but found %s. This patch matches "
                        "exact source text; re-check it against the new version and "
                        "update EXPECTED_VERSION before bumping lib_deps."
                        % (EXPECTED_VERSION, found)
                    )
                break

    header = os.path.join(lib_root, "src", "databus", "Arduino_ESP32RGBPanel.h")
    source = os.path.join(lib_root, "src", "databus", "Arduino_ESP32RGBPanel.cpp")
    for path in (header, source):
        if not os.path.isfile(path):
            fail("expected file missing: %s" % path)

    changed = False

    text = read(header)
    if "getFrameBuffers" not in text:
        if HEADER_ANCHOR not in text:
            fail("could not find the getFrameBuffer declaration to patch in %s" % header)
        write(header, text.replace(HEADER_ANCHOR, HEADER_ANCHOR + HEADER_ADDITION, 1))
        changed = True

    text = read(source)
    if "Arduino_ESP32RGBPanel::presentBuffer" not in text:
        if text.count(".num_fbs = 1,") != 1:
            fail("expected exactly one '.num_fbs = 1,' to raise to 2 in %s" % source)
        text = text.replace(".num_fbs = 1,", ".num_fbs = 2,  // patched: double buffering", 1)
        if CPP_ANCHOR not in text:
            fail("could not find the trailing #endif to append definitions to in %s" % source)
        # Definitions must sit inside the ESP32-S3/P4 guard, so insert before it.
        text = text.replace(CPP_ANCHOR, CPP_ADDITION + CPP_ANCHOR, 1)
        write(source, text)
        changed = True

    print("[patch_gfx] double-buffering patch %s" % ("applied" if changed else "already present"))

    restart_changed = False
    text = read(header)
    if "restartScanout" not in text:
        if RESTART_HEADER_ANCHOR not in text:
            fail("could not find the presentBuffer declaration to patch in %s" % header)
        write(header, text.replace(RESTART_HEADER_ANCHOR, RESTART_HEADER_ANCHOR + RESTART_HEADER_ADDITION, 1))
        restart_changed = True

    text = read(source)
    if "Arduino_ESP32RGBPanel::restartScanout" not in text:
        if CPP_ANCHOR not in text:
            fail("could not find the trailing #endif to append definitions to in %s" % source)
        write(source, text.replace(CPP_ANCHOR, RESTART_CPP_ADDITION + CPP_ANCHOR, 1))
        restart_changed = True

    print("[patch_gfx] scanout re-sync patch %s" % ("applied" if restart_changed else "already present"))


patch()
