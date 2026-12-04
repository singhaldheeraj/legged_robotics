/*
  ServoController.ino
  -------------------
  Controls up to 6 hobby servo motors from serial commands.

  Command format (ASCII, human readable):
      $SERVO,AAAA,BBBB,CCCC,DDDD,EEEE,FFFF,END#
        AAAA..FFFF = pulse width in microseconds (decimal) for servo 1..6
        0000       = do not drive this servo (output off / free)
      $STOP#
        Stop driving all servos (no pulses -> servos are free to move).
        Control resumes when the next $SERVO command is received.

  A newline (\n or \r) is also accepted instead of '#' as command terminator.

  Replies:
      READY,WAITING_FOR_COMMAND          after power up / reset
      OK,SERVO,aaaa,bbbb,cccc,dddd,eeee,ffff
      OK,STOP
      ERR,<reason>

  Power-up safety:
      Servos are NOT attached at power up, so no pulses are generated until
      the first valid $SERVO command arrives.
*/

#include <Servo.h>

// ---------------- User settings ----------------
#define BAUD_RATE 115200 // Serial baud rate (must match PC tool)

#define SERVO1_PIN 3
#define SERVO2_PIN 5
#define SERVO3_PIN 6
#define SERVO4_PIN 9
#define SERVO5_PIN 10
#define SERVO6_PIN 11

#define PULSE_MIN_US 500  // Smallest accepted pulse width
#define PULSE_MAX_US 2500 // Largest accepted pulse width

#define CMD_BUFFER_SIZE 64
// -----------------------------------------------

Servo servo1;
Servo servo2;
Servo servo3;
Servo servo4;
Servo servo5;
Servo servo6;

int servo1Pulse = 0; // 0 = not driven
int servo2Pulse = 0;
int servo3Pulse = 0;
int servo4Pulse = 0;
int servo5Pulse = 0;
int servo6Pulse = 0;

char cmdBuffer[CMD_BUFFER_SIZE];
int cmdLength = 0;
bool receiving = false;

void setup()
{
  Serial.begin(BAUD_RATE);
  // Servos are intentionally NOT attached here (power-up protection).
  Serial.println(F("READY,WAITING_FOR_COMMAND"));
}

void loop()
{
  while (Serial.available() > 0)
  {
    char c = (char)Serial.read();

    if (c == '$')
    {
      // Start of a new command
      receiving = true;
      cmdLength = 0;
      cmdBuffer[cmdLength++] = c;
    }
    else if (receiving)
    {
      if (c == '#' || c == '\n' || c == '\r')
      {
        cmdBuffer[cmdLength] = '\0';
        receiving = false;
        processCommand(cmdBuffer);
      }
      else if (cmdLength < CMD_BUFFER_SIZE - 1)
      {
        cmdBuffer[cmdLength++] = c;
      }
      else
      {
        receiving = false;
        Serial.println(F("ERR,TOO_LONG"));
      }
    }
    // Characters outside of a command are ignored
  }
}

void processCommand(char *cmd)
{
  if (strcmp(cmd, "$STOP") == 0)
  {
    stopAllServos();
  }
  else if (strncmp(cmd, "$SERVO,", 7) == 0)
  {
    processServoCommand(cmd);
  }
  else
  {
    Serial.println(F("ERR,UNKNOWN_COMMAND"));
  }
}

// Returns true if text is 1..5 decimal digits
bool isNumber(const char *text)
{
  int len = strlen(text);
  if (len < 1 || len > 5)
    return false;
  for (int i = 0; i < len; i++)
  {
    if (text[i] < '0' || text[i] > '9')
      return false;
  }
  return true;
}

void processServoCommand(char *cmd)
{
  int values[6];

  strtok(cmd, ","); // skip "$SERVO"

  for (int i = 0; i < 6; i++)
  {
    char *token = strtok(NULL, ",");
    if (token == NULL || !isNumber(token))
    {
      Serial.println(F("ERR,BAD_FORMAT"));
      return;
    }
    long v = atol(token);
    if (v != 0 && (v < PULSE_MIN_US || v > PULSE_MAX_US))
    {
      Serial.print(F("ERR,OUT_OF_RANGE,SERVO"));
      Serial.println(i + 1);
      return;
    }
    values[i] = (int)v;
  }

  char *endToken = strtok(NULL, ",");
  if (endToken == NULL || strcmp(endToken, "END") != 0 || strtok(NULL, ",") != NULL)
  {
    Serial.println(F("ERR,MISSING_END"));
    return;
  }

  // Whole command is valid -> apply it
  servo1Pulse = values[0];
  servo2Pulse = values[1];
  servo3Pulse = values[2];
  servo4Pulse = values[3];
  servo5Pulse = values[4];
  servo6Pulse = values[5];

  updateServo(servo1, SERVO1_PIN, servo1Pulse);
  updateServo(servo2, SERVO2_PIN, servo2Pulse);
  updateServo(servo3, SERVO3_PIN, servo3Pulse);
  updateServo(servo4, SERVO4_PIN, servo4Pulse);
  updateServo(servo5, SERVO5_PIN, servo5Pulse);
  updateServo(servo6, SERVO6_PIN, servo6Pulse);

  Serial.print(F("OK,SERVO"));
  for (int i = 0; i < 6; i++)
  {
    Serial.print(',');
    Serial.print(values[i]);
  }
  Serial.println();
}

void updateServo(Servo &servo, int pin, int pulse)
{
  if (pulse == 0)
  {
    if (servo.attached())
      servo.detach(); // stop pulses -> servo free
    return;
  }
  if (!servo.attached())
  {
    // Set the pulse before attaching so the first pulse is already correct
    servo.writeMicroseconds(pulse);
    servo.attach(pin, PULSE_MIN_US, PULSE_MAX_US);
  }
  servo.writeMicroseconds(pulse);
}

void stopAllServos()
{
  servo1.detach();
  servo2.detach();
  servo3.detach();
  servo4.detach();
  servo5.detach();
  servo6.detach();

  servo1Pulse = 0;
  servo2Pulse = 0;
  servo3Pulse = 0;
  servo4Pulse = 0;
  servo5Pulse = 0;
  servo6Pulse = 0;

  Serial.println(F("OK,STOP"));
}
