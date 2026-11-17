// Serial commands handled by the library. The sketch reads the line and passes it to
// handleCommand(); if that returns false, the sketch handles its own commands (Wi-Fi...).
#include "HotplateCore.h"
#include "HotplateConstants.h"

using namespace hpc;

bool HotplateCore::parseKeyValuePair(const String &input, char separator, String &key, String &value)
{
  int separatorIndex = input.indexOf(separator);
  if (separatorIndex == -1)
    return false;
  key = input.substring(0, separatorIndex);
  value = input.substring(separatorIndex + 1);
  return true;
}

bool HotplateCore::isInteger(const String &s)
{
  if (s.length() == 0)
    return false;
  for (unsigned int i = 0; i < s.length(); i++)
  {
    if (!isDigit(s[i]))
      return false;
  }
  return true;
}

bool HotplateCore::handleCommand(const String &line)
{
  if (line.startsWith("upload"))
    handleUploadCommand(line);
  else if (line.startsWith("pid"))
    handlePidCommand(line);
  else if (line.startsWith("autotune"))
    handleAutotuneCommand(line);
  else if (line.startsWith("ff"))
    handleFeedforwardCommand(line);
  else if (line.equalsIgnoreCase("stop"))
  {
    if (runMode == RunMode::Autotune)
    {
      abortAutotune("Stopped from serial");
    }
    else
    {
      stopRun();
      Serial.println("Stopped.");
    }
  }
  else if (line.equalsIgnoreCase("help"))
    printHelp();
  else
    return false;
  return true;
}

void HotplateCore::printHelp()
{
  Serial.println("Hotplate commands:");
  Serial.println("  upload:N:t,T;t,T;...  (profile N = 0.." + String(HOTPLATE_PROFILE_COUNT - 1) + ", exactly " +
                 String(HOTPLATE_PROFILE_STEPS) + " time,temp pairs)");
  Serial.println("  pid:Kp,Ki,Kd          (current: " + String(Kp, 3) + "," + String(Ki, 4) + "," + String(Kd, 3) + ")");
  Serial.println("  autotune:150          (relay test at 150 C, " + String(AUTOTUNE_MIN_SETPOINT) + ".." +
                 String(AUTOTUNE_MAX_SETPOINT) + "; plate empty and cool, 20-40 min)");
  Serial.println("  stop                  (stops any run or autotune)");
  Serial.println("  ff  ff:on  ff:off     (feedforward " + String(ffEnabled ? "on" : "off") + ")");
}

void HotplateCore::printFeedforward()
{
  Serial.print("Feedforward ");
  Serial.print(ffEnabled ? "ON" : "OFF");
  Serial.print(": loss ");
  Serial.print(ffLossPerC * 100.0f, 3);
  Serial.print(" %/C above ");
  Serial.print(ffAmbient, 1);
  Serial.print(" C, ramp ");
  Serial.print(ffSecPerC * 100.0f, 1);
  Serial.println(" % per C/s");
  if (ffLossPerC > 0)
  {
    Serial.print("  Predicted holding duty: 150 C = ");
    Serial.print(holdingDutyAt(150) * 100.0f, 0);
    Serial.print("%, 200 C = ");
    Serial.print(holdingDutyAt(200) * 100.0f, 0);
    Serial.println("%");
  }
}

// "ff" prints the model, "ff:on" / "ff:off" switches it
void HotplateCore::handleFeedforwardCommand(const String &command)
{
  if (command.equalsIgnoreCase("ff:on"))
  {
    if (ffLossPerC <= 0)
    {
      Serial.println("No feedforward model yet. Run autotune first.");
      return;
    }
    ffEnabled = true;
    saveFeedforward();
  }
  else if (command.equalsIgnoreCase("ff:off"))
  {
    ffEnabled = false;
    saveFeedforward();
  }
  printFeedforward();
}

// "autotune:150"
void HotplateCore::handleAutotuneCommand(const String &command)
{
  int colon = command.indexOf(':');
  String value = (colon < 0) ? String("") : command.substring(colon + 1);
  value.trim();
  if (!isInteger(value))
  {
    Serial.println("Usage: autotune:150  (setpoint " + String(AUTOTUNE_MIN_SETPOINT) + ".." + String(AUTOTUNE_MAX_SETPOINT) +
                   " C, plate empty and cool)");
    return;
  }
  String error;
  if (!startAutotune(value.toInt(), &error))
    Serial.println("Autotune: " + error);
}

// "pid:Kp,Ki,Kd" sets and saves the PID gains
void HotplateCore::handlePidCommand(const String &command)
{
  double p, i, d;
  String args = command.substring(command.indexOf(':') + 1);
  if (command.indexOf(':') < 0 || sscanf(args.c_str(), "%lf,%lf,%lf", &p, &i, &d) != 3 || p < 0 || i < 0 || d < 0)
  {
    Serial.println("Usage: pid:Kp,Ki,Kd  (current: " + String(Kp, 3) + "," + String(Ki, 4) + "," + String(Kd, 3) + ")");
    return;
  }
  Kp = p;
  Ki = i;
  Kd = d;
  resetPid();
  savePidGains();
  Serial.println("PID set to " + String(Kp, 3) + "," + String(Ki, 4) + "," + String(Kd, 3));
}

// Parses "t,T;t,T;..." into exactly HOTPLATE_PROFILE_STEPS pairs
bool HotplateCore::parseProfileSteps(const String &data, int out[][2])
{
  int count = 0;
  unsigned int start = 0;
  while (start <= data.length())
  {
    int end = data.indexOf(';', start);
    if (end < 0)
      end = data.length();
    String pair = data.substring(start, end);
    pair.trim();
    if (pair.length() > 0)
    {
      if (count >= HOTPLATE_PROFILE_STEPS)
        return false;
      String timeStr, tempStr;
      if (!parseKeyValuePair(pair, ',', timeStr, tempStr))
        return false;
      timeStr.trim();
      tempStr.trim();
      if (!isInteger(timeStr) || !isInteger(tempStr))
        return false;
      out[count][0] = timeStr.toInt();
      out[count][1] = tempStr.toInt();
      count++;
    }
    start = end + 1;
  }
  return count == HOTPLATE_PROFILE_STEPS;
}

// "upload:N:t,T;t,T;..." replaces profile N and saves it to flash
void HotplateCore::handleUploadCommand(const String &command)
{
  String rest = command.substring(command.indexOf(':') + 1);
  String indexStr, data;
  if (command.indexOf(':') < 0 || !parseKeyValuePair(rest, ':', indexStr, data))
  {
    Serial.println("Usage: upload:N:t,T;t,T;...  e.g. upload:1:0,25;30,60;60,100;90,120;120,130;150,150;180,180;210,170;240,100;270,25");
    return;
  }
  indexStr.trim();
  if (!isInteger(indexStr))
  {
    Serial.println("Invalid profile number (0 to " + String(HOTPLATE_PROFILE_COUNT - 1) + ")");
    return;
  }

  int steps[HOTPLATE_PROFILE_STEPS][2];
  if (!parseProfileSteps(data, steps))
  {
    Serial.println("Need exactly " + String(HOTPLATE_PROFILE_STEPS) + " time,temp pairs separated by ';'");
    return;
  }
  String error;
  int index = indexStr.toInt();
  if (!setProfileSteps(index, steps, &error))
  {
    Serial.println(error);
    return;
  }
  Serial.println("Profile " + String(index) + " updated and saved.");
}
