/**
 *   GPStarAudio.h
 *   Copyright (C) 2026 GPStar Technologies <contact@gpstartechnologies.com>
 * 
 *   This program is free software; you can redistribute it and/or modify
 *   it under the terms of the GNU General Public License as published by
 *   the Free Software Foundation; either version 3 of the License, or
 *   (at your option) any later version.
 *
 *   This program is distributed in the hope that it will be useful,
 *   but WITHOUT ANY WARRANTY; without even the implied warranty of
 *   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *   GNU General Public License for more details.
 *
 *   You should have received a copy of the GNU General Public License
 *   along with this program; if not, see <https://www.gnu.org/licenses/>.
 */

#pragma once
#include "Arduino.h"

// ---- GPCMD ----
#define GPCMD_GET_VERSION          1
#define GPCMD_GET_SYS_INFO         2
#define GPCMD_TRACK_CONTROL        3
#define GPCMD_STOP_ALL             4
#define GPCMD_MASTER_VOLUME        5
#define GPCMD_TRACK_VOLUME         8
#define GPCMD_AMP_POWER            9
#define GPCMD_TRACK_FADE          10
#define GLCMD_RESUME_ALL_SYNC     11
#define GPCMD_SAMPLERATE_OFFSET   12
#define GPCMD_TRACK_CONTROL_EX    13
#define GPCMD_SET_REPORTING       14
#define GPCMD_SET_TRIGGER_BANK    15
#define GPCMD_GET_TRACK_STATUS    16
#define GPCMD_GET_GPSTAR_HELLO    17
#define GPCMD_LED_ON              18
#define GPCMD_LED_OFF             19
#define GPCMD_SHORT_OVERLOAD_ON   20
#define GPCMD_SHORT_OVERLOAD_OFF  21
#define GPCMD_TRACK_FORCE_ON      22
#define GPCMD_TRACK_FORCE_OFF     23
#define GPCMD_TRACK_QUEUE_CLEAR   25
#define GPCMD_TRACK_CONTROL_QUEUE 26
#define GPCMD_TRACK_CONTROL_CACHE 27
#define GPCMD_SD_TEST_START       28
#define GPCMD_SD_TEST_STOP        29
#define GPCMD_SET_TRACK_VU        30
#define GPCMD_GET_TRACK_TITLE     32
#define GPCMD_RESET_WIFI_PASSWORD 33
#define GPCMD_SET_WIFI_ENABLED    34
#define GPCMD_SET_AUDIO_FORMAT    35
#define GPCMD_GET_AUDIO_FORMAT    36
#define GPCMD_TRACK_VARISPEED     37
#define GPCMD_TRACK_VARISPEED_RAMP 38

// ---- GPStar Audio II Audio Format ----
#define GPSTAR_AUDIO_16BIT_44100  0
#define GPSTAR_AUDIO_32BIT_48000  1
#define GPSTAR_AUDIO_UNKNOWN      255
#define GPSTAR_FORMAT_OK          0
#define GPSTAR_FORMAT_INVALID     1
#define GPSTAR_FORMAT_BUSY        2
#define GPSTAR_FORMAT_FAILED      3
#define GPSTAR_FORMAT_UNAVAILABLE 4

// ---- GPRCV ----
#define GPTRACK_PLAY_SOLO         0
#define GPTRACK_PLAY_POLY         1
#define GPTRACK_PAUSE             2
#define GPTRACK_RESUME            3
#define GPTRACK_STOP              4
#define GPTRACK_LOOP_ON           5
#define GPTRACK_LOOP_OFF          6
#define GPTRACK_LOAD              7
#define GPTRACK_RAPID_PLAY        8
#define GPTRACK_RAPID_DELAY       9

// ---- GPRCV ----
#define GPRCV_TRACK_VU            31
#define GPRCV_VERSION_STRING      129
#define GPRCV_SYSTEM_INFO         130
#define GPRCV_STATUS              131
#define GPRCV_TRACK_REPORT        132
#define GPRCV_TRACK_REPORT_EX     133
#define GPRCV_GPSTAR_HELLO        134
#define GPRCV_SD_TEST_PROGRESS    135
#define GPRCV_SD_RESULTS          136
#define GPRCV_TRACK_TITLE         137
#define GPRCV_AUDIO_FORMAT        138
#define GP_TRACK_TITLE_MAX        56

// ---- Misc ----
#define GP_MSG_MAXLEN             64
#ifdef GPSTAR_AUDIO2_SUPPORT
#define GP_NUM_CHANNELS           90
#else
#define GP_NUM_CHANNELS           14
#endif
#define GP_VS_LEN                 21
#define GPSTAR_HELLO_LEN          9

// ---- Protocol ----
#define GP_S1                     0xF0
#define GP_S2                     0xAA
#define GP_EM                     0x55

struct CommandData {
  uint8_t  buf = 0;
  uint16_t trk = 0;
  uint8_t  cmd = 0;
  uint8_t  code = 0;
  uint8_t  bank = 0;
  bool lock = false;

  bool useDelay1 = false;
  uint16_t trk1_start_time = 0;

  bool useTrack2 = false;
  uint16_t trk2 = 0;

  bool loop_trk2 = false;

  bool useDelay2 = false;
  uint16_t trk2_start_time = 0;

  bool useRapid = false;
  uint16_t rapid_time = 0;
};

class gpstarAudio {
public:
  gpstarAudio() {;}
  ~gpstarAudio() {;}
  void start(Stream& _port);
  void update(void);
  void flush(void);
  
  void parse(uint8_t b);
  void resetParser();
  void handleMessage();

  void setReporting(bool enable);
  void setAmpPwr(bool enable);
  bool getVersion(char *gpTmp);
  uint16_t getNumTracks(void);
  uint16_t getVersionNumber(void);
  bool isTrackPlaying(uint16_t trk);
  void masterGain(int16_t gain);
  void stopAllTracks(void);
  void resumeAllInSync(void);
  void trackPlaySolo(uint16_t trk);
  void trackPlaySolo(uint16_t trk, bool lock);
  void trackPlaySolo(uint16_t trk, bool lock, uint16_t i_trk_start_delay);
  void trackPlaySolo(uint16_t trk, bool lock, uint16_t i_trk_start_delay, uint16_t trk2, bool loop_trk2, uint16_t trk2_start_time);
  void trackPlayPoly(uint16_t trk);
  void trackPlayPoly(uint16_t trk, bool lock);
  void trackPlayPoly(uint16_t trk, bool lock, uint16_t i_trk_start_delay);
  void trackPlayPoly(uint16_t trk, bool lock, uint16_t i_trk_start_delay, uint16_t trk2, bool loop_trk2, uint16_t trk2_start_time);
  void trackRapidPlay(uint16_t trk, uint16_t i_rapid_play);
  void trackRapidDelay(uint16_t trk, uint16_t i_rapid_delay);
  void trackQueueClear(void);
  void trackLoad(uint16_t trk);
  void trackLoad(uint16_t trk, bool lock);
  void trackStop(uint16_t trk);
  void trackPause(uint16_t trk);
  void trackResume(uint16_t trk);
  void trackLoop(uint16_t trk, bool enable);
  bool trackVarispeed(uint16_t trk, float percent); // GPStar Audio II
  void trackVarispeedRamp(uint16_t trk, float percent, uint32_t durationMs); // GPStar Audio II
  void trackGain(uint16_t trk, int16_t gain);
  void trackFade(uint16_t trk, int16_t gain, uint16_t time, bool stopFlag = false);
  void samplerateOffset(int16_t offset);
  void setTriggerBank(uint8_t bank);
  void trackPlayingStatus(uint16_t trk);
  bool currentTrackStatus(uint16_t trk);
  bool trackCounterReset(void);
  void resetTrackCounter(bool bReset);
  bool isTrackCounterReset(void);
  void resetTrackCounter(void);
  void serialFlush(void);
  void requestVersionString(void);
  void requestSystemInfo(void);
  void hello(void);
  void gpstarLEDStatus(bool enable);
  bool gpstarSetAudioFormat(uint8_t mode); // GPStar Audio II
  void gpstarRequestAudioFormat(); // GPStar Audio II
  uint8_t getAudioFormat() const { return gpFormat; } // GPStar Audio II
  void gpstarSetWiFiEnabled(bool enable);  // GPStar Audio II
  void gpstarResetWiFiPassword(void);  // GPStar Audio II
  void gpstarShortTrackOverload(bool enable);
  void gpstarTrackForce(bool enable);
  void setTrackVu(uint16_t trk, bool enable);
  bool wasSysInfoRcvd(void);
  bool gpstarAudioHello(void);

  // Micro SD Card Testing.
  void gpstarSDCardTestStart(void);
  void gpstarSDCardTestStop(void);
  void resetSDTestResults(void);
  uint8_t getSDTestProgress(void);
  uint32_t getSDTestBlockReadCount(void);
  uint32_t getSDTestMinReadTimeUs(void);
  uint32_t getSDTestMaxReadTimeUs(void);
  uint32_t getSDTestUnder1ms(void);
  uint32_t getSDTestFrom1To2ms(void);
  uint32_t getSDTestFrom2To3ms(void);
  uint32_t getSDTestFrom3To5ms(void);
  uint32_t getSDTestOver5ms(void);
  uint32_t getSDTestReadErrors(void);
  uint32_t getUint32(uint8_t *buffer, uint8_t index);

  uint8_t getVu(void);

  // Call update() until trackTitleReceived() is true. An empty title means unavailable.
  void requestTrackTitle(uint16_t track);
  bool trackTitleReceived() const { return gpTitleReceived; }
  uint16_t getTrackTitleNumber() const { return gpTitleTrack; }
  const char* getTrackTitle() const { return gpTitle; }

private:
  void gpBuildCommand(const CommandData& cmd);
  Stream* GPStarSerial;

  uint8_t gpRec[GP_MSG_MAXLEN];
  uint8_t gpChannelCount=0;
  uint8_t gpCounterRx = 0;
  uint8_t gpLengthRx = 0;
  uint8_t gpVu = 0;
  uint8_t gpFormatCommand = 0;
  uint8_t gpFormat = GPSTAR_AUDIO_UNKNOWN;
  bool gpTitleReceived = false;
  uint16_t gpTitleTrack = 0;
  char gpTitle[GP_TRACK_TITLE_MAX + 1] = {};

  uint16_t gpChannelData[GP_NUM_CHANNELS];
  uint16_t gpTrackCount = 0;
  uint16_t gpVersion = 0;
  uint16_t currentTrack;

  // Micro SD card testing results.
  uint8_t sdTestProgress = 0;
  uint32_t blockReadCount = 0;
  uint32_t minReadTimeUs = 0xFFFFFFFFUL;
  uint32_t maxReadTimeUs = 0;
  uint32_t under1ms = 0;
  uint32_t from1To2ms = 0;
  uint32_t from2To3ms = 0;
  uint32_t from3To5ms = 0;
  uint32_t over5ms = 0;
  uint32_t readErrors = 0;

  bool gpReceivedVersion;
  bool sysInfoRcvd;
  bool gpInfoReceived;
  bool gpCurrentTrackStatus;
  bool trackCounter;

  char charVer[GP_VS_LEN];
};