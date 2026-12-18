unsigned long messageCount = 0;

void setup() {
  Serial.begin(115200);
}

void loop() {
  const auto flashMiB = static_cast<unsigned long>(ESP.getFlashChipSize() / (1024 * 1024));
  const auto psramMiB = static_cast<unsigned long>(ESP.getPsramSize() / (1024 * 1024));

  Serial.printf("MCP_OK count=%lu flash=%lu MiB psram=%lu MiB\n",
                ++messageCount, flashMiB, psramMiB);
  delay(1000);
}
