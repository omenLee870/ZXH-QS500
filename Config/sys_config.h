#ifndef __SYS_CONFIG_H
#define __SYS_CONFIG_H

/**
 * @brief 全局项目目标选择
 * 每次编译新项目时，只需在这里切换宏定义即可
 */

//#define PROJECT_TARGET_TLGX        // TLGX项目（当前基线）
 #define PROJECT_TARGET_QS500    // QS500定制款

/* 目标选择检查：必须且只能开启一个 */
#if ((defined(PROJECT_TARGET_TLGX) ? 1 : 0) + \
     (defined(PROJECT_TARGET_QS500) ? 1 : 0)) != 1
    #error "Exactly one project target must be defined."
#endif

/* 根据选择的项目包含对应的参数文件 */
#if defined(PROJECT_TARGET_TLGX)
    #include "target_tlgx.h"
#elif defined(PROJECT_TARGET_QS500)
    #include "target_qs500.h"
#else
    #error "No project target defined! Please check sys_config.h"
#endif

/* 目标配置完整性检查 */
#include "target_requirements.h"

#endif
