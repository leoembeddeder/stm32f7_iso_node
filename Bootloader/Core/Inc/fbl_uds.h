#ifndef FBL_UDS_H
#define FBL_UDS_H

#include <stdbool.h>
#include <stdint.h>

#include "fbl_shared.h"
#include "syn_param.h"

#ifdef __cplusplus
extern "C" {
#endif

void fbl_uds_init(bool start_in_programming_session,
                  SYN_ParamStore *meta_store,
                  SYN_FBL_BootMeta *meta,
                  uint8_t active_slot);

void fbl_uds_loop_us(uint32_t dt_us);

bool fbl_uds_is_downloading(void);

#ifdef __cplusplus
}
#endif

#endif /* FBL_UDS_H */
