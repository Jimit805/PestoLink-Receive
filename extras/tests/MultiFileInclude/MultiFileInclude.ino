// Build test (not an example): PestoLink-Receive.h included from two files must link.
// Before the .h/.cpp split this failed with "multiple definition of ..." errors.
#include <PestoLink-Receive.h>
#include "Helper.h"

void setup() {
  PestoLink.begin("MultiFileTest");
}

void loop() {
  if (helperConnected()) {
    PestoLink.printTelemetry("ok", "00FF00");   // default arg used from the header
  }
  delay(20);
}
