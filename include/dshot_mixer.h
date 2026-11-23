#ifndef DSHOT_MIXER_H
#define DSHOT_MIXER_H

#include "fc_types.h"
#include <stdbool.h>
#include <stdint.h>

void dshot_mixer_init(void);
void dshot_mixer_arm_sequence(void);

/* Mix Throttle/Roll/Pitch/Yaw -> 4 DShot600 frames and trigger hardware eDMA burst */
void dshot_mixer_write(const mixer_cmd_t *cmd, bool armed);

#endif /* DSHOT_MIXER_H */