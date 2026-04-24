/* Defines  ----------------------------------------------------------*/
#define SENSOR_SAMPLES 1024  //buffer size
#define AXIS 1               //microphone is 1 axis
#define DOWNSAMPLE 8         //microphone as a very high data rate, we downsample it
#define SOUND_MEAN 250         //microphone as a very high data rate, we downsample it
#define SOUND_PEAK 75         //microphone as a very high data rate, we downsample it

/* Prototypes ----------------------------------------------------------*/
void get_microphone_data();  //function to collect buffer of sound
/* Global variables ----------------------------------------------------------*/
static uint16_t neai_ptr = 0;                               //pointers to fill for sound buffer
static float neai_buffer[SENSOR_SAMPLES * AXIS] = { 0.0 };  //souhnd buffer
int const AMP_PIN = A0;                                     // Preamp output pin connected to A0
int state = LOW;
int rstate = 0;
int sub = 0;               //increment to downsample
int rebcount = 0;
/* Setup function ----------------------------------------------------------*/
void setup() {
	pinMode(D8, OUTPUT);
	pinMode(LED_BUILTIN, OUTPUT);
	Serial.begin(115200);
	delay(10);
}
/* Infinite loop ----------------------------------------------------------*/
void loop() {
	get_microphone_data();
}
/* Functions declaration ----------------------------------------------------------*/
void get_microphone_data() {
	static uint16_t temp = 0;  //stock values
	
	
	temp = analogRead(AMP_PIN);
	

	switch (rstate) {
		case 0:
			if ((temp > (SOUND_MEAN + SOUND_PEAK)) || (temp < (SOUND_MEAN - SOUND_PEAK))) {
				//Serial.println(temp);
				if (++rebcount>3){
					rstate = 1;
				}
				
			} else {
				rebcount = 0;
			}

			break;

		case 1:
			//while the buffer is not full
				digitalWrite(D7, HIGH);
			if (neai_ptr < SENSOR_SAMPLES) {
				//we only get a value every DOWNSAMPLE (32 in this case)
				if (sub > DOWNSAMPLE) {
					/* Fill neai buffer with new accel data */
					neai_buffer[neai_ptr] = temp;
					/* Increment neai pointer */
					neai_ptr++;
					sub = 0;  //reset increment
					digitalWrite(D8, state);
					state = !state;
				} else {
					//we read the sample even if we don't use it
					//else it is instantaneous and we don't downsample
					temp = analogRead(AMP_PIN);
				}
				sub++;
			} else {
					digitalWrite(D7, LOW);
				rstate = 0;
				digitalWrite(LED_BUILTIN, LOW);
				//print the buffer values to send them via serial
				for (uint16_t i = 0; i < SENSOR_SAMPLES; i++) {
					Serial.print(neai_buffer[i]);
					Serial.print(" ");
				}
				Serial.print("\n");
				neai_ptr = 0;  //reset the beginning position
				delay(200);
				digitalWrite(LED_BUILTIN, HIGH);
			}
			break;
	}
}
