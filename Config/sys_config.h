#ifndef __SYS_CONFIG_H
#define __SYS_CONFIG_H

/**
 * @file sys_config.h
 * @brief 工程目标选择入口。
 *
 * 所有应用层、驱动层和 BSP 层都通过包含本文件拿到当前目标产品的配置。
 * 新项目切换时只应在这里选择一个 PROJECT_TARGET_xxx，然后由本文件包含对应 target_xxx.h。
 */

/**
 * @brief 全局项目目标选择
 * 每次编译新项目时，只需在这里切换宏定义即可。
 */

/* #define PROJECT_TARGET_TLGX */       /* TLGX 项目（当前基线）。 */
 #define PROJECT_TARGET_QS500           /* QS500 定制款。 */

/* 目标选择检查：必须且只能开启一个 */
#if ((defined(PROJECT_TARGET_TLGX) ? 1 : 0) + \
     (defined(PROJECT_TARGET_QS500) ? 1 : 0)) != 1
    #error "Exactly one project target must be defined."
#endif

/* 根据选择的项目包含对应的参数文件，后续代码只依赖统一宏名，不直接关心目标文件名。 */
#if defined(PROJECT_TARGET_TLGX)
    #include "target_tlgx.h"
#elif defined(PROJECT_TARGET_QS500)
    #include "target_qs500.h"
#else
    #error "No project target defined! Please check sys_config.h"
#endif

/* 目标配置完整性检查：缺少必选宏时在编译期直接报错。 */
#include "target_requirements.h"

#endif
