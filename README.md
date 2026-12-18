# Augment-Glasses
See-through captioning glasses using virtual-image optics to display real-time speech-to-text, helping deaf and hard of hearing users follow conversations

## Arduino sketch

Open [speech_text_screen.ino](Arduino/speech_text_screen/speech_text_screen.ino)
in the Arduino IDE and select **ESP32S3 Dev Module** or, for the ESP32-C3 board with
the built-in 0.42" OLED, **ESP32C3 Dev Module** (esp32 core 3.3 or later in Boards
Manager). The sketch picks the pins and screen for the selected board. Mini S3 and C3
boards only have the native USB port, so also set **Tools > USB CDC On Boot > Enabled**,
or the Serial Monitor stays blank. Install the **U8g2** library (Library Manager) for
the OLED.

**Temporary switches** at the top of the sketch, to remove later:
`OLD_APP_FORMAT` (now `false`) can be set to `true` to send audio the way the iPhone
app from before Oct 19 expects, and `DEMO_RANDOM_WORDS = true` shows random words on
the OLED every 0.5 s while no phone is connected.

### ESP32-C3 with built-in 0.42" OLED

The 72x40 screen is already wired on the board (SDA GPIO 5, SCL GPIO 6). It shows 4
lines of 12 characters. Only the microphone needs wiring:

| INMP441 | ESP32-C3                                       |
|---------|------------------------------------------------|
| SCK     | GPIO 4                                         |
| WS      | GPIO 3                                         |
| SD      | GPIO 1                                         |
| L/R     | GPIO 0 (the sketch holds it LOW: left channel) |
| GND     | GND pin                                        |
| VDD     | 3V3                                            |

GPIO 2, 8 and 9 are avoided because they decide how the C3 boots.

### ESP32-S3 with separate 0.96" OLED

Wiring uses only GPIO 1-13, which mini S3 boards also have.

Wiring (INMP441 I2S microphone):

| INMP441 | ESP32-S3                                         |
|---------|--------------------------------------------------|
| SCK     | GPIO 4                                           |
| WS      | GPIO 5                                           |
| SD      | GPIO 6                                           |
| L/R     | GPIO 2 (the sketch holds it LOW: left channel)   |
| GND     | GND pin                                          |
| VDD     | 3V3                                              |

Wiring (0.96" SSD1306 OLED, 4-pin I2C):

| OLED | ESP32-S3                                   |
|------|--------------------------------------------|
| GND  | GPIO 7 (the sketch holds it LOW as ground) |
| VCC  | 3V3 (spliced with the INMP441's VDD)       |
| SCL  | GPIO 8                                     |
| SDA  | GPIO 9                                     |

Check the pin labels on the OLED; some modules put VCC first. Using GPIOs as the
OLED's ground and the mic's L/R saves splices; it is fine
for caption text, which draws about 5-15 mA (a GPIO can sink about 28 mA), and L/R
draws no current. The mic's own GND stays on a real GND pin, because noise on its
supply ends up in the audio. At startup the Serial Monitor
prints `[OLED] found at 0x3C` if the screen is wired correctly.

The sketch captures 16 kHz, 16-bit mono PCM in 20 ms frames and streams it to the
iPhone app over BLE uncompressed (256 kbps), using Bluetooth 5's faster 2M mode.
If the link is behind, it skips stale audio so captions stay within about 100 ms.
If raw audio still loses over 10% for 3 seconds in a row (other Bluetooth devices on
the phone, long range), it switches to 4:1 IMA ADPCM (64 kbps) and tries raw again
after 1 minute, then 2, 4, up to 10, and on every new connection. Set
`PREFER_RAW_PCM` to `false` to always send ADPCM, which also saves battery. 16 kHz is
what the speech model uses, so a higher sample rate would not help.

Once a second, the Serial Monitor (115200 baud) shows the RMS and peak level in dBFS,
frames per second (should be 50), clipped samples, dropped frames, and the BLE state
(`waiting`, `connected`, or `streaming`), audio format (`pcm` or `adpcm`), PHY (`2M`
is the fast mode), MTU, packets sent per second, and totals of resent (`retry`),
skipped-as-stale (`late`), and lost (`fail`) packets. Adjust `MIC_GAIN_DB` until
speech peaks reach about -12 to -6 dBFS without clipping (22 dB; 24 dB clipped on
close, loud speech).

Captions sent back by the phone are drawn on the OLED (the last 4 lines, word-wrapped)
and printed as `[CAPTION] ...` lines. Set `OLED_MIRROR = true` to flip the text for
viewing through the beam-splitter cube.

## Optics viewer

Open [Optics/optics_viewer.html](Optics/optics_viewer.html) in any browser (no install
or internet needed). It ray-traces the OLED, focusing lens and beam-splitter cube in 3D
and renders what your eye would see of the caption text. Steps 1-4 add one part at a
time, every distance and part size is a slider, and a live diagnosis explains the blur
(focus, pupil size, edge light loss, lens haze, colour fringes) and gives the
screen-to-lens distance for sharp text.

## How it works

Everything goes over BLE:

1. The ESP32-S3 advertises as `AugmentGlasses` and streams the microphone audio.
2. The iPhone app connects, decodes the audio, and transcribes it with Apple's
   on-device speech-to-text (`SpeechAnalyzer`, iOS 26). No audio leaves the phone,
   and it works without cell data after the one-time model download. (A cloud
   speech service may be more accurate, at the cost of needing data; not planned yet.)
3. The app writes the latest caption text back to the ESP32 about 10 times a second.

## iPhone app

The source is in [iOS/AugmentGlasses](iOS/AugmentGlasses). It needs a Mac with
Xcode 26 and an iPhone on iOS 26. A free Apple ID works for testing, but apps it
installs expire after 7 days and must be reinstalled from Xcode.

### One-time setup in Xcode

1. **File > New > Project**, pick the **iOS** tab at the top (not Multiplatform or
   macOS), then **App**. Name it `AugmentGlasses`, interface **SwiftUI**, language
   **Swift**, no storage, no tests.
2. In the project navigator, delete the generated `ContentView.swift` and
   `AugmentGlassesApp.swift` (Move to Trash). Do this before step 3; otherwise Xcode
   names the copies `ContentView 2.swift` and you end up with two of each.
3. Drag the six `.swift` files from `iOS/AugmentGlasses` into the project's
   `AugmentGlasses` group. Check **Copy items if needed** and the app target.
4. Select the project > **AugmentGlasses** target > **General**, and set
   **Minimum Deployments** to **iOS 26.0**. Under **Supported Destinations**, make
   sure **iPhone** is listed (add it with **+** if the project was made as a Mac or
   Multiplatform app).
5. On the **Info** tab, add these two keys under **Custom iOS Target Properties**
   (hover over any row, click **+**, start typing the key name, pick it from the list,
   then double-click the **Value** column and type the text):
   - `Privacy - Bluetooth Always Usage Description`: `Connects to your captioning glasses.`
   - `Privacy - Speech Recognition Usage Description`: `Turns the glasses' audio into captions.`

   This is done in Xcode, before the app is installed. iOS shows the text in the
   permission pop-ups and closes the app if a key is missing.
6. On **Signing & Capabilities**, choose your **Team** (sign in with your Apple ID).
7. Optional app icon: open **Assets** in the project navigator, click **AppIcon**, and
   drag [`iOS/AppIcon-1024.png`](iOS/AppIcon-1024.png) onto the **Any Appearance** slot.
8. Plug in the iPhone, pick it in the run-destination menu at the top of the window
   (it must say your iPhone's name, not **My Mac**), and press **Run**. The
   first time, enable **Settings > Privacy & Security > Developer Mode** on the
   iPhone, and trust your developer certificate under **Settings > General > VPN &
   Device Management**.
