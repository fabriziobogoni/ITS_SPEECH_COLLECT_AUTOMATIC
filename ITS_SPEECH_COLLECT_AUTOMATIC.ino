/* Defines  ----------------------------------------------------------*/
#define SENSOR_SAMPLES 2048  //buffer size
#define AXIS 1               //microphone is 1 axis
#define DOWNSAMPLE 4         //microphone as a very high data rate, we downsample it
#define PREACQ 64            //number of pre-trigger samples to keep (must be < SENSOR_SAMPLES)
#define CALIB_SECONDS 30     //duration of silence calibration at startup

/* Prototypes ----------------------------------------------------------*/
void get_microphone_data();  //function to collect buffer of sound
void calibrate_microphone(); //function to auto-calibrate mean and peak from silence

/* Global variables ----------------------------------------------------------*/
static uint16_t neai_ptr = 0;                               // ring buffer write pointer (always advances mod SENSOR_SAMPLES)
static float neai_buffer[SENSOR_SAMPLES * AXIS] = { 0.0 }; // sound buffer (used as ring buffer)
static uint16_t post_trigger_count = 0;                     // samples acquired after trigger
static uint16_t trigger_start = 0;                          // ring-buffer index at trigger moment (start of PREACQ window)
int const AMP_PIN = A0;                                     // Preamp output pin connected to A0
int state = LOW;
int rstate = 0;
int sub = 0;    // downsample counter
int rebcount = 0;

// Calibration results (computed in setup, used at runtime)
float sound_mean = 0.0;
float sound_peak = 0.0;

/* Setup function ----------------------------------------------------------*/
void setup() {
  pinMode(D8, OUTPUT);
  pinMode(LED_BUILTIN, OUTPUT);
  Serial.begin(115200);
  delay(10);

  // Blink LED to signal calibration start
  Serial.println("# Calibrazione in corso: silenzio per 30 secondi...");
  for (int i = 0; i < 6; i++) {
    digitalWrite(LED_BUILTIN, HIGH);
    delay(150);
    digitalWrite(LED_BUILTIN, LOW);
    delay(150);
  }

  calibrate_microphone();

  Serial.print("# Calibrazione completata. MEAN=");
  Serial.print(sound_mean);
  Serial.print("  PEAK=");
  Serial.println(sound_peak);

  // Solid LED for 1 second to signal ready
  digitalWrite(LED_BUILTIN, HIGH);
  delay(1000);
  digitalWrite(LED_BUILTIN, LOW);
}

/* Infinite loop ----------------------------------------------------------*/
void loop() {
  get_microphone_data();
}

/* Functions declaration ----------------------------------------------------------*/

// ---------------------------------------------------------------------------
// calibrate_microphone()
//   Listens for CALIB_SECONDS seconds (same downsampling as runtime).
//   Computes:
//     sound_mean  = average of all acquired samples
//     sound_peak  = 3 * standard deviation  (covers ~99.7% of noise floor)
// ---------------------------------------------------------------------------
void calibrate_microphone() {
  // Estimate number of downsampled samples in CALIB_SECONDS.
  // Each "kept" sample costs (DOWNSAMPLE+1) raw reads * ~110 µs each on R4.
  // We use a large static array; if RAM is tight, reduce CALIB_SECONDS or
  // stream-compute mean/variance instead (Welford's algorithm below).

  // We use Welford's online algorithm to avoid storing all samples.
  double mean_acc  = 0.0;  // running mean
  double M2_acc    = 0.0;  // running sum of squared deviations
  uint32_t n       = 0;    // sample count

  uint32_t start_ms = millis();
  uint32_t end_ms   = start_ms + (uint32_t)CALIB_SECONDS * 1000UL;

  int calib_sub = 0;

  while (millis() < end_ms) {
    uint16_t raw = analogRead(AMP_PIN);

    if (calib_sub > DOWNSAMPLE) {
      // Welford's online mean + variance update
      n++;
      double delta = (double)raw - mean_acc;
      mean_acc += delta / n;
      double delta2 = (double)raw - mean_acc;
      M2_acc += delta * delta2;
      calib_sub = 0;

      // Blink LED gently every ~4000 kept samples to show activity
      if ((n % 4000) == 0) {
        digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
      }
    } else {
      analogRead(AMP_PIN); // discard (mirrors runtime behaviour)
    }
    calib_sub++;
  }

  // Compute final statistics
  sound_mean = (float)mean_acc;

  if (n > 1) {
    double variance = M2_acc / (n - 1);          // sample variance
    double stddev   = sqrt(variance);
    sound_peak = (float)(3.0 * stddev);          // 3-sigma threshold
  } else {
    sound_peak = 75.0;  // fallback default
  }

  // Safety floor: avoid a near-zero peak that would trigger constantly
  if (sound_peak < 10.0) sound_peak = 10.0;
}

// ---------------------------------------------------------------------------
// get_microphone_data()
//   Same state machine as before, but uses sound_mean / sound_peak variables
//   computed by calibrate_microphone() instead of hardcoded #defines.
// ---------------------------------------------------------------------------
void get_microphone_data() {
  static uint16_t temp = 0;  // stock values

  temp = analogRead(AMP_PIN);

  switch (rstate) {

    // ----------------------------------------------------------------
    // STATE 0: continuous ring-buffer fill + trigger detection
    // ----------------------------------------------------------------
    case 0:
      // Downsample: only store every DOWNSAMPLE-th sample
      if (sub > DOWNSAMPLE) {
        // Write into ring buffer at current pointer, then advance
        neai_buffer[neai_ptr] = temp;
        neai_ptr = (neai_ptr + 1) % SENSOR_SAMPLES;
        sub = 0;

        // Trigger detection (debounced) — uses calibrated thresholds
        if ((temp > (sound_mean + sound_peak)) || (temp < (sound_mean - sound_peak))) {
          if (++rebcount > 3) {
            rebcount = 0;

            trigger_start = (neai_ptr - PREACQ + SENSOR_SAMPLES) % SENSOR_SAMPLES;
            post_trigger_count = 0;

            rstate = 1;
            digitalWrite(D7, HIGH);
          }
        } else {
          rebcount = 0;
        }
      } else {
        temp = analogRead(AMP_PIN);
      }
      sub++;
      break;

    // ----------------------------------------------------------------
    // STATE 1: acquire (SENSOR_SAMPLES - PREACQ) post-trigger samples
    // ----------------------------------------------------------------
    case 1:
      if (post_trigger_count < (SENSOR_SAMPLES - PREACQ)) {
        if (sub > DOWNSAMPLE) {
          // Write post-trigger sample into ring buffer
          neai_buffer[neai_ptr] = temp;
          neai_ptr = (neai_ptr + 1) % SENSOR_SAMPLES;
          post_trigger_count++;
          sub = 0;

          digitalWrite(D8, state);
          state = !state;
        } else {
          temp = analogRead(AMP_PIN);
        }
        sub++;
      } else {
        // Buffer complete: PREACQ pre-trigger + (SENSOR_SAMPLES-PREACQ) post-trigger
        digitalWrite(D7, LOW);
        digitalWrite(LED_BUILTIN, LOW);

        // Print buffer in chronological order starting from trigger_start
        for (uint16_t i = 0; i < SENSOR_SAMPLES; i++) {
          uint16_t idx = (trigger_start + i) % SENSOR_SAMPLES;
          Serial.print(neai_buffer[idx]);
          Serial.print(" ");
        }
        Serial.print("\n");

        // Reset for next acquisition
        rstate = 0;
        sub = 0;
        rebcount = 0;

        delay(200);
        digitalWrite(LED_BUILTIN, HIGH);
      }
      break;
  }
}
