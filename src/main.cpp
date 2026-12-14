/*
ESP32-S3 H264 video player designed for boards with no PSRAM (like the Cardputer ADV)
Encode videos with:
ffmpeg -i input.mp4 -c:v libx264 -profile:v baseline -tune fastdecode -preset veryslow\
 -vf "format=yuv420p, scale=240:136, fps=30" -x264opts slices=1:ref=1 -an output.264
And their audio tracks with:
ffmpeg -i input.mp4 -vn -ac 1 -ar 22050 -c:a pcm_u8 -f u8 input.pcm
 */

#include <Arduino.h>
#include <SPI.h>
#include <SD.h>
#include "lgfx_config.h"
#include "esp_heap_caps.h"
#include "message_box.h"
#include "file_picker.h"
#include "pcm_playback.h"
#include "keypad_input.h"
#include "color_conv.h"
extern "C" {
#include "esp_h264_dec.h"
#include "esp_h264_dec_sw.h"
}



static LGFX tft;
VideoPlayerKeypad keyboard;

// SD card
#define SD_CS 12
#define SD_MOSI 14
#define SD_MISO 39
#define SD_SCK 40
#define SD_FREQ 40000000

static SPIClass sdSPI(HSPI);
// Video
// Debug: 1 = ignore chroma and show only the Y plane (grayscale)
#define DEBUG_LUMA_ONLY 0

constexpr uint16_t VID_W = 240;
constexpr uint16_t VID_W_MB = (VID_W + 15) & ~15u;
constexpr uint16_t VID_H = 135;
constexpr uint16_t VID_H_MB = (VID_H + 15) & ~15u;

#define FRAME_US 33333  // 30 fps

#define STRIP_H 16  // rows per DMA strip (must be even)
static uint16_t *strip[2];  // two small RGB565 DMA buffers
static uint32_t stripCounter = 0;

static esp_h264_dec_handle_t dec = nullptr;
esp_h264_resolution_t h264_res {0,0};
esp_h264_dec_param_sw_handle_t dec_param;
// Plane pointers of the most recently decoded picture (owned by the decoder)
static const uint8_t *gY, *gU, *gV;
static size_t gSize = 0;  // size in bytes of the decoder's output buffer

// Annex-B NAL reader
#define NAL_BUF_SIZE (32 * 1024)
#define NAL_READ_CHUNK (8 * 1024)

static uint8_t *nalBuf = nullptr;
static size_t nalLen = 0;   // valid bytes in nalBuf
static size_t nalPos = 0;   // bytes of the previously returned NAL (dropped on next call)
static bool nalEof = false;
static bool nalOverflow = false;
static uint32_t nalBase = 0;    // file offset of nalBuf[0]
static uint32_t nalOffset = 0;
static File vidFile;

// Rewind
#define REWIND_STEP_MS 200    // time each keyframe stays on screen while rewinding
#define MAX_KEYFRAMES 512    // keyframe index size (4 KB)

PcmPlayer pcm_player;
#define DEFAULT_VOL 0.0f
#define AUDIO_VOL_STEP 0.05f


String secondsToMinSec(unsigned int totalSeconds) {

  unsigned int minutes = totalSeconds / 60;
  unsigned int seconds = totalSeconds % 60;

  char buf[12];
  sprintf(buf, "%u:%02u", minutes, seconds);
  return String(buf);
}

std::optional<String> audioTrackExists(const String& name)
{
    const int dot = name.lastIndexOf('.');
    if (dot < 0) {
        return std::nullopt;
    }
    String audio_track_fname = name.substring(0, dot);
    audio_track_fname.toLowerCase();
    audio_track_fname += ".pcm";
    Serial.println(audio_track_fname);
    if(SD.exists(audio_track_fname)) return audio_track_fname;
    return std::nullopt;
}

static int findStartCode(const uint8_t *d, size_t n, size_t from) {
  for (size_t i = from; i + 2 < n; i++) {
    if (d[i + 2] > 1) { i += 2; continue; }
    if (d[i] == 0 && d[i + 1] == 0 && d[i + 2] == 1) return (int)i;
  }
  return -1;
}

static void nalReset(uint32_t base = 0) {
  nalBase = base;
  nalLen = nalPos = 0;
  nalEof = false;
  nalOverflow = false;
}

// Returns pointer/size of next NAL (including its start code). Pointer is valid until next call.
static bool nextNal(uint8_t *&p, size_t &n) {
  if (nalPos > 0) {
    memmove(nalBuf, nalBuf + nalPos, nalLen - nalPos);
    nalLen -= nalPos;
    nalBase += nalPos;
    nalPos = 0;
  }
  for (;;) {
    int first = (nalLen >= 3) ? findStartCode(nalBuf, nalLen, 0) : -1;
    if (first > 0) {  // skip leading junk
      memmove(nalBuf, nalBuf + first, nalLen - first);
      nalLen -= first;
      nalBase += first;
    }
    if (first >= 0) {
      int next = (nalLen > 3) ? findStartCode(nalBuf, nalLen, 3) : -1;
      if (next >= 0) {
        size_t end = next;
        while (end > 3 && nalBuf[end - 1] == 0) end--;  // trailing zero of 4-byte start codes
        p = nalBuf;
        n = end;
        nalPos = next;
        nalOffset = nalBase;
        return true;
      }
    }
    if (nalEof) {
      if (first < 0 || nalLen < 4) return false;
      size_t end = nalLen;
      while (end > 3 && nalBuf[end - 1] == 0) end--;
      p = nalBuf;
      n = end;
      nalPos = nalLen;
      nalOffset = nalBase;
      return true;
    }
    if (nalLen >= NAL_BUF_SIZE) {  // single NAL larger than the buffer
      nalOverflow = true;
      return false;
    }
    size_t want = min((size_t)NAL_READ_CHUNK, NAL_BUF_SIZE - nalLen);
    size_t r = vidFile.read(nalBuf + nalLen, want);
    if (r == 0) nalEof = true;
    else nalLen += r;
  }
}

static uint32_t keyOff[MAX_KEYFRAMES]; 
static uint32_t keyFrames[MAX_KEYFRAMES]; 
static int keyCount = 0;


// Records a keyframe seen during forward playback (or re-seen after a rewind).
static void recordKeyframe(uint32_t startOff, uint32_t frameNo) {
  if (keyCount > 0 && frameNo <= keyFrames[keyCount - 1]) return;  // already known (after a rewind)
  if (keyCount >= MAX_KEYFRAMES) {
    static bool warned = false;
    if (!warned) { warned = true; Serial.println("Keyframe index full - cannot rewind past this point further"); }
    return;
  }
  keyOff[keyCount] = startOff;
  keyFrames[keyCount] = frameNo;
  keyCount++;
}



// Converts rows [rowStart, rowStart+nRows) of an I420 picture to RGB565 (BT.601 limited range).
// dst holds nRows * VID_W pixels.
static void i420ToRgb565(const uint8_t *yP, const uint8_t *uP, const uint8_t *vP,
                         int yStride, int cStride, int rowStart, int nRows, uint16_t *dst) {
  for (int r = 0; r < nRows; r += 2) {
    int row = rowStart + r;
    const uint8_t *y0 = yP + row * yStride;
    const uint8_t *y1 = y0 + yStride;
    const uint8_t *u = uP + (row >> 1) * cStride;
    const uint8_t *v = vP + (row >> 1) * cStride;
    uint16_t *d0 = dst + r * VID_W;
    uint16_t *d1 = d0 + VID_W;
    bool hasRow1 = (r + 1) < nRows;  // 135 is odd: the last row has no partner

    for (int x = 0; x < VID_W; x += 2) {
#if DEBUG_LUMA_ONLY
      int cu = 0, cv = 0;
#else
      int cu = u[x >> 1] - 128;
      int cv = v[x >> 1] - 128;
#endif
      int rOff = 409 * cv;
      int gOff = -100 * cu - 208 * cv;
      int bOff = 516 * cu;

      d0[x]     = YCbCrToRGB565(y0[x],     rOff, gOff, bOff);
      d0[x + 1] = YCbCrToRGB565(y0[x + 1], rOff, gOff, bOff);
      if (hasRow1) {
        d1[x]     = YCbCrToRGB565(y1[x],     rOff, gOff, bOff);
        d1[x + 1] = YCbCrToRGB565(y1[x + 1], rOff, gOff, bOff);
      }
    }
  }
}

// Convert + push the current picture to the display strip by strip, overlapping DMA with conversion.
static void showFrame() {
  for (int row = 0; row < VID_H; row += STRIP_H) {
    int n = min(STRIP_H, VID_H - row);
    uint16_t *buf = strip[stripCounter++ & 1];
    i420ToRgb565(gY, gU, gV, VID_W, VID_W / 2, row, n, buf);
    tft.waitDMA();  // previous strip finished (and buffer we just wrote is no longer in use)
    tft.pushImageDMA(0, row, VID_W, n, buf);
  }
}

// --- Decoder ---
static void printHeap(const char *tag) {
  Serial.printf("[%s] free internal: %u, largest block: %u\n", tag,
                (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
}

static bool decoderOpen() {
  esp_h264_dec_cfg_sw_t cfg = {};
  cfg.pic_type = ESP_H264_RAW_FMT_I420;
  if (esp_h264_dec_sw_new(&cfg, &dec) != ESP_H264_ERR_OK) return false;
  if (esp_h264_dec_open(dec) != ESP_H264_ERR_OK) return false;
  return true;
}

static void decoderClose() {
  if (dec) {
    esp_h264_dec_close(dec);
    esp_h264_dec_del(dec);
    dec = nullptr;
  }
}

// Feeds one NAL. Returns 1 if a picture was produced (planes in gY/gU/gV), 0 if not, -1 on error.
static int decodeNal(uint8_t *nal, size_t len) {
  esp_h264_dec_in_frame_t in = {};
  esp_h264_dec_out_frame_t out = {};
  in.raw_data.buffer = nal;
  in.raw_data.len = len;

  int result = 0;
  while (in.raw_data.len > 0) {
    esp_h264_err_t ret = esp_h264_dec_process(dec, &in, &out);
    
    if (h264_res.width == 0) {
      esp_h264_dec_sw_get_param_hd(dec, &dec_param);
      esp_h264_dec_get_resolution(dec_param, &h264_res);
    }
    
    if (ret != ESP_H264_ERR_OK) return -1;

    if (out.outbuf && out.out_size > 0) {
      size_t hy = h264_res.height;
      size_t wy = h264_res.width;
      static bool logged = false;
      if (!logged) {
        logged = true;
        Serial.printf("Decoder output: out_size=%u -> Y rows=%u (exact 4:2:0 size for %ux%u = %u)\n",
                      (unsigned)out.out_size, (unsigned)hy, (unsigned)hy, (unsigned)wy, (unsigned)(wy * hy));
                    }
      if (hy != VID_H_MB) {
        Serial.printf("Unexpected output size %u - assuming %hu rows\n", (unsigned)out.out_size, (unsigned short) VID_H_MB);
        hy = VID_H_MB;
      }
      if (wy != VID_W_MB) {
        Serial.printf("Unexpected output size %u - assuming %hu columns\n", (unsigned)out.out_size, (unsigned short) VID_W_MB);
        wy = VID_W_MB;
      }
      size_t ySize = wy * hy;
      size_t cPlane = (out.out_size - ySize) / 2;
      gSize = out.out_size;
      gY = out.outbuf;
      gU = gY + ySize;
      gV = gU + cPlane;
      result = 1;
    }
    if (in.consume == 0) break;
    in.raw_data.buffer += in.consume;
    in.raw_data.len -= in.consume;
  }
  return result;
}

// Seeks to a keyframe access unit, decodes it and shows it. Returns false on any error.
static bool showKeyframeAt(uint32_t off) {
  if (!vidFile.seek(off)) return false;
  nalReset(off);
  uint8_t *nal;
  size_t n;
  while (nextNal(nal, n)) {
    int o = (nal[2] == 1) ? 3 : 4;
    uint8_t t = nal[o] & 0x1F;
    int r = decodeNal(nal, n);
    if (r < 0) return false;
    if (t == 5) {
      if (r != 1) return false;
      showFrame();
      return true;
    }
    if (t == 1) return false;  // hit a P slice without finding the IDR
  }
  return false;
}

static int getCurKeyframeIdx(uint32_t frames) {
  uint32_t cur = frames ? frames - 1 : 0;
  int idx = -1;
  for (int i = keyCount - 1; i >= 0; i--) {
    if (keyFrames[i] < cur) { idx = i; break; }
  }
  return idx;
}

// --- Playback ---
static bool playFile(const char *path) {
  vidFile = SD.open(path, FILE_READ);
  if (!vidFile) {
    Serial.printf("Cannot open %s\n", path);
    return false;
  }
  
  std::optional<String> audio_fname = audioTrackExists(path);
  if (audio_fname != std::nullopt) {
    pcm_player.play(audio_fname.value().c_str());
  }
  
  Serial.printf("Playing %s (%u bytes)\n", path, (unsigned)vidFile.size());

  nalReset();
  printHeap("before decoder open");
  if (!decoderOpen()) {
    Serial.println("Decoder open failed");
    vidFile.close();
    return false;
  }
  printHeap("after decoder open");
  // Significantly reduces performance so we leave it off during playback and use __builtin_bswap16 instead.
  tft.startWrite();
  uint32_t frames = 0;
  uint32_t shown = 0;
  uint32_t groupOff = 0;
  bool haveGroup = false;
  int64_t nextDeadline = micros();
  uint32_t t0 = micros();
  bool ok = true;
  bool paused = false;
  bool fast_forward = false;
  bool schedule_stop_ff = false;
  int ff_start_keyframe = 0;
  keyCount = 0;
  uint8_t *nal;
  size_t nalSize;
  auto lAdjustVol = [&](float new_vol) {
    String vol_ind = String(static_cast<uint8_t>(new_vol*100.0f)) + "%";
    messageBoxDraw(tft, -15, "Volume", vol_ind.c_str(), TFT_WHITE,
    TFT_WHITE, 2, 2, 4);
    pcm_player.setVolume(0.0f);
    delay(200);
    pcm_player.setVolume(new_vol);
  };
  auto lSyncAudio = [&]() {
    pcm_player.seekMs((frames*FRAME_US)/1000);
  };
  auto lPreviousKeyframe = [&]() {
    int idx = getCurKeyframeIdx(frames);
    if (idx < 0) return;   // already at the start of the video
    Serial.print("Going back to keyframe idx=");
    Serial.print(idx);
    Serial.print(" keyOff=");
    Serial.print(keyOff[idx]);
    Serial.print(" frame=");
    Serial.println(keyFrames[idx]);

    if (!showKeyframeAt(keyOff[idx])) {
      Serial.println("Rewind: keyframe decode failed");
      return;
    }
    frames = keyFrames[idx] + 1;

  };
  auto lDrawTimestamp = [&]() {
    String timestamp = secondsToMinSec(static_cast<unsigned int>(frames*static_cast<float>(FRAME_US)/1000000.0f));
    tft.drawString(timestamp, 9, 9);
  };
  
  auto lStopFastForward = [&]() 
  {
    fast_forward = 0;
    pcm_player.resume();
    lSyncAudio();
  };

  tft.setTextSize(2);
  tft.setTextColor(TFT_WHITESMOKE);
  keyboard.resetKeyStateChangedAll();
  while (nextNal(nal, nalSize)) {
    int off = (nal[2] == 1) ? 3 : 4;
    uint8_t nalType = nal[off] & 0x1F;

    if (nalType == 7 && nalSize > (size_t)off + 3) {  // SPS: report profile/level
      Serial.printf("SPS: profile_idc=%u level_idc=%u (level %u.%u)\n",
                    nal[off + 1], nal[off + 3], nal[off + 3] / 10, nal[off + 3] % 10);
    }
    if (nalType == 7 && !haveGroup) {
      groupOff = nalOffset;
      haveGroup = true;
    }

    int32_t thisOff = nalOffset;

    if (!fast_forward||nalType == 5) {
      int r = decodeNal(nal, nalSize);
    
      if (r < 0) {
        Serial.printf("Decode error on NAL type %u - aborting file\n", nalType);
        printHeap("at error");
        messageBoxDraw(tft, -15, "Decode error", "Playback aborted.", TFT_WHITE,
        TFT_WHITE, 2, 2, 4);
        ok = false;
        break;
      }
      if (r == 0) continue;  // SPS/PPS/SEI etc. produce no picture
    }
    if (nalType != 1 && nalType != 5) continue; 
    if (nalType == 5) recordKeyframe(haveGroup ? groupOff : thisOff, frames);
    haveGroup = false;
    if (!fast_forward) {
      // Pace to 30 fps
      nextDeadline += FRAME_US;
      int64_t now = micros();
      if (now < nextDeadline) {
        int64_t wait = nextDeadline - now;
        if (wait > 2000) vTaskDelay(pdMS_TO_TICKS((uint32_t)(wait / 1000) - 1));  // sleep: lets IDLE run
        while ((int64_t)micros() < nextDeadline) { }                               // fine-grained remainder
      } else if (now - nextDeadline > 2 * FRAME_US) {
        nextDeadline = now;  // fell behind; resync instead of fast-forwarding
      }

    }

    frames++;
   
    if (!fast_forward||nalType == 5) {
      shown++;
      showFrame();
      if (fast_forward) {
        lDrawTimestamp();
      }
    }
    if (!fast_forward&&!(frames%120)) {
      if (abs(static_cast<int>((frames*FRAME_US)/1000 - pcm_player.positionMs())) > 200){
        Serial.println("Resync audio...");
        lSyncAudio(); 
      }
    }
    if (schedule_stop_ff && fast_forward) {
      if (nalType == 5) {
        schedule_stop_ff = false;
        lStopFastForward();
      } else {
        continue;
      }
    } 
    do {
      keyboard.updateKeyStatus();
      if (keyboard.getKey(VP_KEY_ESC)) {
        goto exit_video;

      } 
      else if (keyboard.keyPressed(VP_KEY_PAUSE)) {
        paused = !paused;
        paused ? pcm_player.pause() : pcm_player.resume();
        fast_forward = 0;
        if (paused) tft.drawString("PAUSED", 9, tft.height() - tft.fontHeight() - 9);

      } 
      else if (keyboard.getKey(VP_KEY_VOL_DN)) {
          if (pcm_player.volume() > 0.0f){
            lAdjustVol(pcm_player.volume()-AUDIO_VOL_STEP);
          }
      } 
      else if (keyboard.getKey(VP_KEY_VOL_UP)) {
        if (pcm_player.volume() < 1.0f){
          lAdjustVol(pcm_player.volume()+AUDIO_VOL_STEP);
        }
      }
      else if(keyboard.keyPressed(VP_KEY_REWIND)) {
        pcm_player.pause();
        while (keyboard.getKey(VP_KEY_REWIND)) {
          lPreviousKeyframe();
          lDrawTimestamp();
          if (paused) tft.drawString("PAUSED", 9, tft.height() - tft.fontHeight() - 9);
          delay(REWIND_STEP_MS);
          keyboard.updateKeyStatus();
        }
        if (!paused) {
          pcm_player.resume();
          lSyncAudio();
        }
      }
      else if (keyboard.keyChanged(VP_KEY_FASTFORWARD)) {
        if (keyboard.getKey(VP_KEY_FASTFORWARD))
        {
          fast_forward = 1;
          ff_start_keyframe = getCurKeyframeIdx(frames);
          pcm_player.pause();
        }
        else if (!paused) 
        {
          if (ff_start_keyframe == getCurKeyframeIdx(frames)) {
            schedule_stop_ff = true;
          } else {
            lPreviousKeyframe();
            lStopFastForward();
          }
        }
      }

      if (paused) {
        vTaskDelay(static_cast<TickType_t>(20 / portTICK_PERIOD_MS));
      } 
    } while (paused);
    
  }
  exit_video:
  if (nalOverflow) Serial.println("A NAL is bigger than NAL_BUF_SIZE - re-encode with lower bitrate or enlarge the buffer");

  tft.waitDMA();
  tft.endWrite();
  decoderClose();
  vidFile.close();  
  pcm_player.stop();
  float secs = (micros() - t0) / 1e6f;
  Serial.printf("Done: %u frames, %.1f fps\n", (unsigned)shown, shown / secs);
  return ok;
}

static void showError(const char *msg) {
  tft.fillScreen(TFT_BLACK);
  tft.setTextColor(TFT_RED, TFT_BLACK);
  tft.setTextSize(1);
  tft.setCursor(4, 4);
  tft.println(msg);
  Serial.println(msg);
}

// Pushes red / green / blue bars through the exact same DMA path the video uses.
// Expected, top to bottom: RED, GREEN, BLUE.
static void displaySelfTest() {
  const uint16_t cols[3] = {__builtin_bswap16(0xF800), __builtin_bswap16(0x07E0), __builtin_bswap16(0x001F)};
  tft.startWrite();
  for (int i = 0; i < 3; i++) {
    tft.waitDMA();
    for (int j = 0; j < VID_W * 15; j++) strip[0][j] = cols[i];
    for (int j = 0; j < 3; j++) {
      tft.waitDMA();
      tft.pushImageDMA(0, i * 45 + j * 15, VID_W, 15, strip[0]);
    }
  }
  tft.waitDMA();
  tft.endWrite();
  messageBoxDraw(tft, -15, "Cardputer ADV", "H.264 Video Player", TFT_WHITE, TFT_WHITE,2,2,4);
  delay(2000);
}


void setup() {
  Serial.begin(115200);
  //disableCore1WDT();  // decode loop can hog core 1 for long stretches when behind schedule
  Wire.begin(KEYPAD_SDA, KEYPAD_SCL, 400000);
  if(keyboard.begin(Wire)) {
    Serial.println("Failed to initialize keypad!");
    while (0) {};
  }
  
  tft.init();
  tft.setRotation(1);  // landscape 240x135 (use 3 if the image is upside down)
  tft.fillScreen(TFT_BLACK);
  pcm_player.begin(&Wire);
  pcm_player.setVolume(DEFAULT_VOL);

  for (int i = 0; i < 2; i++) {
    strip[i] = (uint16_t *)heap_caps_malloc(VID_W * STRIP_H * 2, MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
    if (!strip[i]) { showError("Strip buffer alloc failed"); while (true) delay(1000); }
  }
  nalBuf = (uint8_t *)heap_caps_malloc(NAL_BUF_SIZE, MALLOC_CAP_8BIT);
  if (!nalBuf) { showError("NAL buffer alloc failed"); while (true) delay(1000); }

  displaySelfTest();
  
  sdSPI.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);
  if (!SD.begin(SD_CS, sdSPI, SD_FREQ, "/sd", 2)) {
    showError("SD init failed");
    while (true) delay(1000);
  }



  printHeap("setup done");
}

void loop() {
  char outPath[kMaxPath] {};
  tft.fillScreen(TFT_BLACK);

  while (!strcmp(outPath, "")) {
    filePicker(tft, outPath, kMaxPath);
  }
  tft.fillScreen(TFT_BLACK);
  messageBoxDraw(tft, -15, "Loading", "video file...", TFT_WHITE,
                           TFT_WHITE, 2, 2, 4);
  if(!playFile(outPath)) {
    keyboard.waitAllKeysReleased();
    while (!keyboard.anyKey()) 
    {
      keyboard.updateKeyStatus();
      vTaskDelay(20 / portTICK_PERIOD_MS);
    }
  };
}

