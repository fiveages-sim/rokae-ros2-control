/**
 * @file diagnosis.h
 * @brief 诊断相关接口
 * @copyright Copyright (C) 2025 ROKAE (Beijing) Technology Co., LTD. All Rights Reserved.
 * Information in this file is the intellectual property of Rokae Technology Co., Ltd,
 * And may contains trade secrets that must be stored and viewed confidentially.
 */

#ifndef ROKAEAPI_DIAGNOSIS_H_
#define ROKAEAPI_DIAGNOSIS_H_

#if defined(_MSC_VER) && (_MSC_VER >= 1200)
#pragma once
#endif // defined(_MSC_VER) && (_MSC_VER >= 1200)

#include <unordered_map>
#include <vector>
#include <string>

#include "base.h"

namespace rokae {
  /**
   * @brief 诊断选项
   */
  enum class DiagnosisOpt {
    diagnosisEnable, ///< 诊断功能开关
    delayMotion, ///< 延时运动
    realtimeThreadTimeout, ///< 实时线程超时警告
    reportTurnRegionWarning, ///< 上报转弯区警告
  };

  /**
   * @brief 诊断数据类型
   */
  enum class DiagnosisDataType {
    collisionDetection,
    fcError,
    jntJump,
    rciError,
    safetyControlRscSlaveComError,
    safetyMonitorCollaboration,
    safetyMonitorNormal
  };

  /**
   * @struct DiagnosisDataFileInfo
   * @brief 控制器上的诊断数据文件信息
   */
  struct DiagnosisDataFileInfo {
    std::string name; ///< 文件名；未完成的临时包可能没有 .zip 后缀
    std::string size; ///< 控制器返回的文件大小字符串（原始值，SDK 不统一单位）
  };

 // 前置声明
 class XService;

 /**
  * @class Diagnosis
  * @brief 诊断类
  */
 class XCORE_API Diagnosis {

  public:

   /// @cond DO_NOT_DOCUMENT
   explicit Diagnosis(std::shared_ptr<XService> rpc);
   virtual ~Diagnosis();

   /**
   * @brief 开关诊断功能
   * @param enable 是否打开
   * @param ec 错误码
   */
  void setDiagnosisOption(DiagnosisOpt opt, bool enable, error_code &ec) noexcept;

  /**
   * @brief 获取各项诊断数据是否打开
   * @param ec 错误码
   * @return 各项诊断数据是否打开
   */
  std::unordered_map<DiagnosisOpt, bool> getDiagnosisOptionStatus(error_code &ec) noexcept;

  /**
   * @brief 获取各项诊断数据状态
   * @param ec 错误码
   * @return 各项诊断数据状态
   */
  std::unordered_map<DiagnosisDataType, bool> getDiagnosisDataStatus(error_code &ec) noexcept;

  /**
   * @brief 设置多项诊断数据状态
   * @param statusMap 诊断数据状态
   * @param ec 错误码
   */
  void setDiagnosisDataStatus(const std::unordered_map<DiagnosisDataType, bool> &statusMap, error_code &ec) noexcept;

  /**
   * @brief 在控制器上保存诊断数据
   * @param ec 错误码
   */
   void saveDiagnosisData(error_code &ec) noexcept;

  /**
   * @brief 获取控制器上的诊断数据文件列表
   * @param ec 错误码
   * @return 文件信息列表；失败时为空
   */
   std::vector<DiagnosisDataFileInfo> getDiagnosisDataFileList(error_code &ec) noexcept;

  /**
   * @brief 下载诊断数据文件到本地
   * @param filename 控制器侧文件名（来自 getDiagnosisDataFileList，建议选择已完成的 .zip）
   * @param local_filename 本地保存路径（含文件名）
   * @param ec 错误码
   * @note 通过 FileTransfer：RPC file_trans + TCP 12541，远程目录为 "./diagnosis"
   */
   void downloadDiagnosisData(const std::string &filename, const std::string &local_filename, error_code &ec) noexcept;

   XCORESDK_DECLARE_IMPL
   /// @endcond
 };

} // namespace rokae

#endif // ROKAEAPI_DIAGNOSIS_H_
