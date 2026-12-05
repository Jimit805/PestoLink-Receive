#include <PestoLink-Receive.h>   // second include of the header
#include "Helper.h"

bool helperConnected() {
  return PestoLink.isConnected() && !PestoLink.keyHeld(Key::Space);
}
