/**
 * @file file_transfer.h
 * @brief Generic controller file upload/download (TCP 12541 + RPC file_trans)
 * @copyright Copyright (C) 2026 ROKAE (Beijing) Technology Co., LTD. All Rights Reserved.
 * Information in this file is the intellectual property of Rokae Technology Co., Ltd,
 * And may contains trade secrets that must be stored and viewed confidentially.
 */

#ifndef ROKAEAPI_FILE_TRANSFER_H_
#define ROKAEAPI_FILE_TRANSFER_H_

#if defined(_MSC_VER) && (_MSC_VER >= 1200)
#pragma once
#endif // defined(_MSC_VER) && (_MSC_VER >= 1200)

#include <memory>
#include <string>

#include "base.h"

namespace rokae {

 // forward declarations
 class XService;

 /**
  * @class FileTransfer
  * @brief Upload/download files via RPC handshake then TCP port 12541
  *
  * Protocol matches pendant FileTcpClient:
  * - upload: file_trans.file.upload.set_param -> send raw bytes -> wait {msg:success}
  * - download: file_trans.file.download.set_param -> send 'd' -> receive size bytes
  */
 class XCORE_API FileTransfer {
  public:
   /// @cond DO_NOT_DOCUMENT
   explicit FileTransfer(std::shared_ptr<XService> rpc);
   virtual ~FileTransfer();
   /// @endcond

   /**
    * @brief Upload a local file to a controller directory
    * @param remote_dir controller directory (RPC field: dir)
    * @param local_path local file path
    * @param ec error code
    */
   void uploadFile(const std::string &remote_dir, const std::string &local_path,
                   error_code &ec) noexcept;

   /**
    * @brief Download a controller file to local path
    * @param remote_dir controller directory (RPC field: file_dir)
    * @param remote_name controller file name (RPC field: file_name)
    * @param local_path local save path (including file name)
    * @param ec error code
    */
   void downloadFile(const std::string &remote_dir, const std::string &remote_name,
                     const std::string &local_path, error_code &ec) noexcept;

   XCORESDK_DECLARE_IMPL
 };

}  // namespace rokae

#endif  // ROKAEAPI_FILE_TRANSFER_H_
