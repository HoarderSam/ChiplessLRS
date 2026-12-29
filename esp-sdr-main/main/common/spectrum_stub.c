#include "spectrum.h"

bool spectrum_command(const char *line, unsigned frequency_mhz, spectrum_acquire_fn acquire) {
    (void)line;
    (void)frequency_mhz;
    (void)acquire;
    return false;
}

bool spectrum_fft_init(void) {
    return false;
}

spectrum_workspace_t spectrum_workspace(void) {
    spectrum_workspace_t ws = {0};
    return ws;
}
