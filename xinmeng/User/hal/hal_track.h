#ifndef __HAL_TRACK_H__
#define __HAL_TRACK_H__

#include "common_typedef.h"

void hal_track_init(void);
void hal_track_update(track_state_t *out);

#endif /* __HAL_TRACK_H__ */
