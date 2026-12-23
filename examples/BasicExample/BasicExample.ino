/**
 *   GPStar Audio example usage.
 *   Copyright (C) 2024 GPStar Technologies <contact@gpstartechnologies.com>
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
 *
 *
 *   Instructions for usage with a Arduino Uno or Arduino Nano.
 *   1. Download and install AltSoftSerial library.
 *   2. Copy the wav files from the example folder to a Micro SD Card.
 *   3. Connect 4 wires from the UNO or Nano to the GPStar UART connector / pins:

 *   UNO / Nano            GPStar Audio
 *   ----------            ------------
 *      GND      <----->       GND
 *      5V       <----->       5V
 *     Pin 8     <----->       TX
 *     Pin 9     <----->       RX
 */


#ifndef GPSTAR_SD_CARD_TEST
  // Set to 0 to not run the SD card test.
  // Set to 1 to run the SD Card test. The SD card test output data is set to print the data out to the hardware serial port.
  #define GPSTAR_SD_CARD_TEST 0
#endif

#include <AltSoftSerial.h> // When using AltSoftSerial.
AltSoftSerial altSerial;
#include <HardwareSerial.h> // When using hardware serial.

/* 
  GPStar Audio II brings 90 channels of stereo polyphonic audio playback and WiFi connectivity. To save RAM this library defaults to 14 channels. 
   To enable full 90-channel support, please define GPSTAR_AUDIO2_SUPPORT before including GPStarAudio.h in your program.
*/
//#define GPSTAR_AUDIO2_SUPPORT
#include <GPStarAudio.h>
gpstarAudio gpstar;

bool b_gpstar_audio_found = false;
int i_number_of_tracks = 0;

#if GPSTAR_SD_CARD_TEST
  bool b_gpstar_testing = false;
  uint8_t i_progress = 0;
#endif

void setup() {
  // A quick delay to allow GPStar Audio to boot up.
  delay(1000);

  Serial.begin(9600);

  // Please note: GPStar Audio uses 57600 baudrate by default. You can configure this by adding the setting to the Micro SD Card ini configuration file. Please see the README.MD file for more information.
  altSerial.begin(57600); // When using AltSoftSerial.
  gpstar.start(altSerial);
  
  // Hardware Serial
  //Serial3.begin(57600); // When using hardware serial. Pick the serial port you want to use.
  //gpstar.start(Serial3);

  delay(10);

  // Allow time for hello command and other data to respond.
  gpstar.hello();

  delay(500);

  if(gpstar.gpstarAudioHello()) {
    // Stop all tracks.
    gpstar.stopAllTracks();

    // Get the number of tracks on the Micro SD Card.
    i_number_of_tracks = gpstar.getNumTracks();

    b_gpstar_audio_found = true;

    #if GPSTAR_SD_CARD_TEST
      b_gpstar_testing = true;
      gpstar.gpstarSDCardTestStart(); // A test can take up to 30 minutes to perform.
    #endif
  }
}

void loop() {
  gpstar.update();

  #if GPSTAR_SD_CARD_TEST
    if(i_progress != gpstar.getSDTestProgress()) {
      i_progress = gpstar.getSDTestProgress();
      Serial.print("SD card testing progress: ");
      Serial.print(i_progress);
      Serial.println("%");
    }

    if(i_progress == 100 & b_gpstar_testing == true) {
      delay(5000); // Give some time to receive the result data.
      gpstar.update(); // Process the data.

      b_gpstar_testing = false;

      Serial.print("Block Read Count: ");
      Serial.println(gpstar.getSDTestBlockReadCount());
      
      Serial.print("Min Read Time (ms): ");
      Serial.println(gpstar.getSDTestMinReadTimeUs() / 1000.0, 3);

      Serial.print("Max Read Time: (ms) ");
      Serial.println(gpstar.getSDTestMaxReadTimeUs() / 1000.0, 3);

      Serial.print("Read Errors: ");
      Serial.println(gpstar.getSDTestReadErrors());

      Serial.print("< 1 ms: ");
      Serial.println(gpstar.getSDTestUnder1ms());
      
      Serial.print("1 to < 2 ms: ");
      Serial.println(gpstar.getSDTestFrom1To2ms());

      Serial.print("2 to < 3 ms: ");
      Serial.println(gpstar.getSDTestFrom2To3ms());

      Serial.print("3 to < 5 ms: ");
      Serial.println(gpstar.getSDTestFrom3To5ms());

      Serial.print("> 5 ms: ");
      Serial.println(gpstar.getSDTestOver5ms());
    }
  #else
    if(b_gpstar_audio_found == true) {
      // Play track 1 at 100% volume and set it to loop.
      gpstar.trackGain(1, 0);
      gpstar.trackPlayPoly(1);
      gpstar.trackLoop(1, 1);

      delay(5000);

      // Play track 2 at 100% volume. The track will stop playing after it has ended.
      gpstar.trackGain(2, 0);
      gpstar.trackPlayPoly(2);

      delay(5000);

      // Fade in track 3 over 4 seconds to 100% volume, and let it loop
      gpstar.trackGain(3, -70);
      gpstar.trackPlayPoly(3);
      gpstar.trackFade(3, 0, 4000, 0);
      gpstar.trackLoop(3, 1);

      delay(10000);

      // Pause track 1
      gpstar.trackPause(1);

      delay(5000);

      // Stop track 2
      gpstar.trackStop(2);

      // Then resume track 1
      gpstar.trackResume(1);

      delay(5000);

      // Fade out track 3 over 4 seconds and have it stop when the fade has ended.
      gpstar.trackFade(3, -59, 4000, 1);

      delay(5000);

      // Stop all tracks.
      gpstar.stopAllTracks();

      delay(2000);

      // Set the volume of track 1 and 2 to 100%.
      gpstar.trackGain(1, 0);
      gpstar.trackGain(2, 0);

      // Play track 2 right away, and when there is 10 milliseconds left to go in track 2, play track 1 and have track 1 loop.
      gpstar.trackPlayPoly(2, true, 0, 1, true, 10);

      delay(5000);

      // Stop all tracks.
      gpstar.stopAllTracks();

      delay(2000);

      // Set the volume to track 1 to the lowest. Then have track one fade in ove 2 seconds after a 5 second delay. Then when there is 50 milliseconds left to go in track 1, play track 2 and have track 2 loop.
      gpstar.trackGain(1, -70);
      gpstar.trackPlayPoly(1, true, 5000, 2, true, 50);
      gpstar.trackFade(1, 0, 2000, 0);

      delay(5000);    
    }
  #endif
}

void exampleGetTrackVue() {
  gpstar.update();

  if(b_gpstar_audio_found == true) {    
    // Play track 1 at 100% volume and set it to loop.
    gpstar.trackGain(500, 0);
    gpstar.trackPlayPoly(500);
    gpstar.trackLoop(500, 1);
    gpstar.setTrackVu(500, 1);

    b_gpstar_audio_found = false;
  }

  Serial.print(gpstar.getVu());
}

void exampleGetTrackTitle() {
  gpstar.update();

  // Returns the meta data of the track title field of a wav file.
  if(b_gpstar_audio_found == true) {  
    gpstar.requestTrackTitle(500);

    b_gpstar_audio_found = false;
  }

  if(gpstar.trackTitleReceived() && gpstar.getTrackTitleNumber() == 500) {
    const char* title = gpstar.getTrackTitle();
    Serial.println(title);
  }
}