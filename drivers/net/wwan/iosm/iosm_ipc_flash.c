// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2020-2021 Intel Corporation.
 */

#include "iosm_ipc_coredump.h"
#include "iosm_ipc_devlink.h"
#include "iosm_ipc_flash.h"

/* This function will pack the data to be sent to the modem using the
 * payload, payload length and pack id
 */
static int ipc_flash_proc_format_ebl_pack(struct iosm_flash_data *flash_req,
					  u32 pack_length, u16 pack_id,
					  u8 *payload, u32 payload_length)
{
	u16 checksum = pack_id;
	u32 i;

	if (payload_length + IOSM_EBL_HEAD_SIZE > pack_length)
		return -EINVAL;

	flash_req->pack_id = cpu_to_le16(pack_id);
	flash_req->msg_length = cpu_to_le32(payload_length);
	checksum += (payload_length >> IOSM_EBL_PAYL_SHIFT) +
		     (payload_length & IOSM_EBL_CKSM);

	for (i = 0; i < payload_length; i++)
		checksum += payload[i];

	flash_req->checksum = cpu_to_le16(checksum);

	return 0;
}

/* validate the response received from modem and
 * check the type of errors received
 */
static int ipc_flash_proc_check_ebl_rsp(void *hdr_rsp, void *payload_rsp)
{
	struct iosm_ebl_error  *err_info = payload_rsp;
	u16 *rsp_code = hdr_rsp;
	u32 i;

	if (*rsp_code == IOSM_EBL_RSP_BUFF) {
		for (i = 0; i < IOSM_MAX_ERRORS; i++) {
			if (!err_info->error[i].error_code) {
				pr_err("EBL: error_class = %d, error_code = %d",
				       err_info->error[i].error_class,
				       err_info->error[i].error_code);
			}
		}
		return -EINVAL;
	}

	return 0;
}

/* Send data to the modem */
static int ipc_flash_send_data(struct iosm_devlink *ipc_devlink, u32 size,
			       u16 pack_id, u8 *payload, u32 payload_length)
{
	struct iosm_flash_data flash_req;
	int ret;

	ret = ipc_flash_proc_format_ebl_pack(&flash_req, size,
					     pack_id, payload, payload_length);
	if (ret) {
		dev_err(ipc_devlink->dev, "EBL2 pack failed for pack_id:%d",
			pack_id);
		goto ipc_free_payload;
	}

	ret = ipc_imem_sys_devlink_write(ipc_devlink, (u8 *)&flash_req,
					 IOSM_EBL_HEAD_SIZE);
	if (ret) {
		dev_err(ipc_devlink->dev, "EBL Header write failed for Id:%x",
			pack_id);
		goto ipc_free_payload;
	}

	ret = ipc_imem_sys_devlink_write(ipc_devlink, payload, payload_length);
	if (ret) {
		dev_err(ipc_devlink->dev, "EBL Payload write failed for Id:%x",
			pack_id);
	}

ipc_free_payload:
	return ret;
}

/**
 * ipc_flash_link_establish - Flash link establishment
 * @ipc_imem:           Pointer to struct iosm_imem
 *
 * Returns:     0 on success and failure value on error
 */
int ipc_flash_link_establish(struct iosm_imem *ipc_imem)
{
	u8 ler_data[IOSM_LER_RSP_SIZE];
	u32 bytes_read;

	/* Allocate channel for flashing/cd collection */
	ipc_imem->ipc_devlink->devlink_sio.channel =
					ipc_imem_sys_devlink_open(ipc_imem);

	if (!ipc_imem->ipc_devlink->devlink_sio.channel)
		goto chl_open_fail;

	if (ipc_imem_sys_devlink_read(ipc_imem->ipc_devlink, ler_data,
				      IOSM_LER_RSP_SIZE, &bytes_read))
		goto devlink_read_fail;

	if (bytes_read != IOSM_LER_RSP_SIZE)
		goto devlink_read_fail;

	return 0;

devlink_read_fail:
	ipc_imem_sys_devlink_close(ipc_imem->ipc_devlink);
chl_open_fail:
	return -EIO;
}

/* Receive data from the modem */
static int ipc_flash_receive_data(struct iosm_devlink *ipc_devlink, u32 size,
				  u8 *mdm_rsp)
{
	u8 mdm_rsp_hdr[IOSM_EBL_HEAD_SIZE];
	u32 bytes_read;
	int ret;

	ret = ipc_imem_sys_devlink_read(ipc_devlink, mdm_rsp_hdr,
					IOSM_EBL_HEAD_SIZE, &bytes_read);
	if (ret) {
		dev_err(ipc_devlink->dev, "EBL rsp to read %d bytes failed",
			IOSM_EBL_HEAD_SIZE);
		goto ipc_flash_recv_err;
	}

	if (bytes_read != IOSM_EBL_HEAD_SIZE) {
		ret = -EINVAL;
		goto ipc_flash_recv_err;
	}

	ret = ipc_imem_sys_devlink_read(ipc_devlink, mdm_rsp, size,
					&bytes_read);
	if (ret) {
		dev_err(ipc_devlink->dev, "EBL rsp to read %d bytes failed",
			size);
		goto ipc_flash_recv_err;
	}

	if (bytes_read != size) {
		ret = -EINVAL;
		goto ipc_flash_recv_err;
	}

	ret = ipc_flash_proc_check_ebl_rsp(mdm_rsp_hdr + 2, mdm_rsp);

ipc_flash_recv_err:
	return ret;
}

/* Function to send command to modem and receive response */
static int ipc_flash_send_receive(struct iosm_devlink *ipc_devlink, u16 pack_id,
				  u8 *payload, u32 payload_length, u8 *mdm_rsp)
{
	size_t frame_len = IOSM_EBL_DW_PACK_SIZE;
	int ret;

	if (pack_id == FLASH_SET_PROT_CONF)
		frame_len = IOSM_EBL_W_PACK_SIZE;

	ret = ipc_flash_send_data(ipc_devlink, frame_len, pack_id, payload,
				  payload_length);
	if (ret)
		goto ipc_flash_send_rcv;

	ret = ipc_flash_receive_data(ipc_devlink,
				     frame_len - IOSM_EBL_HEAD_SIZE, mdm_rsp);

ipc_flash_send_rcv:
	return ret;
}

/**
 * ipc_flash_boot_set_capabilities  - Set modem boot capabilities in flash
 * @ipc_devlink:        Pointer to devlink structure
 * @mdm_rsp:            Pointer to modem response buffer
 *
 * Returns:             0 on success and failure value on error
 */
int ipc_flash_boot_set_capabilities(struct iosm_devlink *ipc_devlink,
				    u8 *mdm_rsp)
{
	ipc_devlink->ebl_ctx.ebl_sw_info_version =
			ipc_devlink->ebl_ctx.m_ebl_resp[EBL_RSP_SW_INFO_VER];
	ipc_devlink->ebl_ctx.m_ebl_resp[EBL_SKIP_ERASE] = IOSM_CAP_NOT_ENHANCED;
	ipc_devlink->ebl_ctx.m_ebl_resp[EBL_SKIP_CRC] = IOSM_CAP_NOT_ENHANCED;

	if (ipc_devlink->ebl_ctx.m_ebl_resp[EBL_CAPS_FLAG] &
							IOSM_CAP_USE_EXT_CAP) {
		if (ipc_devlink->param.erase_full_flash)
			ipc_devlink->ebl_ctx.m_ebl_resp[EBL_OOS_CONFIG] &=
				~((u8)IOSM_EXT_CAP_ERASE_ALL);
		else
			ipc_devlink->ebl_ctx.m_ebl_resp[EBL_OOS_CONFIG] &=
				~((u8)IOSM_EXT_CAP_COMMIT_ALL);
		ipc_devlink->ebl_ctx.m_ebl_resp[EBL_EXT_CAPS_HANDLED] =
				IOSM_CAP_USE_EXT_CAP;
	}

	/* Write back the EBL capability to modem
	 * Request Set Protcnf command
	 */
	return ipc_flash_send_receive(ipc_devlink, FLASH_SET_PROT_CONF,
				     ipc_devlink->ebl_ctx.m_ebl_resp,
				     IOSM_EBL_RSP_SIZE, mdm_rsp);
}

/* Read the SWID type and SWID value from the EBL */
int ipc_flash_read_swid(struct iosm_devlink *ipc_devlink, u8 *mdm_rsp)
{
	struct iosm_flash_msg_control cmd_msg;
	struct iosm_swid_table *swid;
	char ebl_swid[IOSM_SWID_STR];
	int ret;

	if (ipc_devlink->ebl_ctx.ebl_sw_info_version !=
			IOSM_EXT_CAP_SWID_OOS_PACK)
		return -EINVAL;

	cmd_msg.action = cpu_to_le32(FLASH_OOSC_ACTION_READ);
	cmd_msg.type = cpu_to_le32(FLASH_OOSC_TYPE_SWID_TABLE);
	cmd_msg.length = cpu_to_le32(IOSM_MSG_LEN_ARG);
	cmd_msg.arguments = cpu_to_le32(IOSM_MSG_LEN_ARG);

	ret = ipc_flash_send_receive(ipc_devlink, FLASH_OOS_CONTROL,
				     (u8 *)&cmd_msg, IOSM_MDM_SEND_16, mdm_rsp);
	if (ret)
		goto ipc_swid_err;

	cmd_msg.action = cpu_to_le32(*((u32 *)mdm_rsp));

	ret = ipc_flash_send_receive(ipc_devlink, FLASH_OOS_DATA_READ,
				     (u8 *)&cmd_msg, IOSM_MDM_SEND_4, mdm_rsp);
	if (ret)
		goto ipc_swid_err;

	swid = (struct iosm_swid_table *)mdm_rsp;
	dev_dbg(ipc_devlink->dev, "SWID %x RF_ENGINE_ID %x", swid->sw_id_val,
		swid->rf_engine_id_val);

	snprintf(ebl_swid, sizeof(ebl_swid), "SWID: %x, RF_ENGINE_ID: %x",
		 swid->sw_id_val, swid->rf_engine_id_val);

	devlink_flash_update_status_notify(ipc_devlink->devlink_ctx, ebl_swid,
					   NULL, 0, 0);
ipc_swid_err:
	return ret;
}

/* Function to check if full erase or conditional erase was successful */
static int ipc_flash_erase_check(struct iosm_devlink *ipc_devlink, u8 *mdm_rsp)
{
	int ret, count = 0;
	u16 mdm_rsp_data;

	/* Request Flash Erase Check */
	do {
		mdm_rsp_data = IOSM_MDM_SEND_DATA;
		ret = ipc_flash_send_receive(ipc_devlink, FLASH_ERASE_CHECK,
					     (u8 *)&mdm_rsp_data,
					     IOSM_MDM_SEND_2, mdm_rsp);
		if (ret)
			goto ipc_erase_chk_err;

		mdm_rsp_data = *((u16 *)mdm_rsp);
		if (mdm_rsp_data > IOSM_MDM_ERASE_RSP) {
			dev_err(ipc_devlink->dev,
				"Flash Erase Check resp wrong 0x%04X",
				mdm_rsp_data);
			ret = -EINVAL;
			goto ipc_erase_chk_err;
		}
		count++;
		msleep(IOSM_FLASH_ERASE_CHECK_INTERVAL);
	} while ((mdm_rsp_data != IOSM_MDM_ERASE_RSP) &&
		(count < (IOSM_FLASH_ERASE_CHECK_TIMEOUT /
		IOSM_FLASH_ERASE_CHECK_INTERVAL)));

	if (mdm_rsp_data != IOSM_MDM_ERASE_RSP) {
		dev_err(ipc_devlink->dev, "Modem erase check timeout failure!");
		ret = -ETIMEDOUT;
	}

ipc_erase_chk_err:
	return ret;
}

/* Full erase function which will erase the nand flash through EBL command */
static int ipc_flash_full_erase(struct iosm_devlink *ipc_devlink, u8 *mdm_rsp)
{
	u32 erase_address = IOSM_ERASE_START_ADDR;
	struct iosm_flash_msg_control cmd_msg;
	u32 erase_length = IOSM_ERASE_LEN;
	int ret;

	dev_dbg(ipc_devlink->dev, "Erase full nand flash");
	cmd_msg.action = cpu_to_le32(FLASH_OOSC_ACTION_ERASE);
	cmd_msg.type = cpu_to_le32(FLASH_OOSC_TYPE_ALL_FLASH);
	cmd_msg.length = cpu_to_le32(erase_length);
	cmd_msg.arguments = cpu_to_le32(erase_address);

	ret = ipc_flash_send_receive(ipc_devlink, FLASH_OOS_CONTROL,
				     (unsigned char *)&cmd_msg,
				     IOSM_MDM_SEND_16, mdm_rsp);
	if (ret)
		goto ipc_flash_erase_err;

	ipc_devlink->param.erase_full_flash_done = IOSM_SET_FLAG;
	ret = ipc_flash_erase_check(ipc_devlink, mdm_rsp);

ipc_flash_erase_err:
	return ret;
}

/* Logic for flashing all the Loadmaps available for individual fls file */
static int ipc_flash_download_region(struct iosm_devlink *ipc_devlink,
				     const struct firmware *fw, u8 *mdm_rsp)
{
	u32 raw_len, rest_len = fw->size - IOSM_DEVLINK_HDR_SIZE;
	struct iosm_devlink_image *fls_data;
	__le32 reg_info[2]; /* 0th position region address, 1st position size */
	u32 nand_address;
	char *file_ptr;
	int ret;

	fls_data = (struct iosm_devlink_image *)fw->data;
	file_ptr = (void *)(fls_data + 1);
	nand_address = le32_to_cpu(fls_data->region_address);
	reg_info[0] = cpu_to_le32(nand_address);

	if (!ipc_devlink->param.erase_full_flash_done) {
		reg_info[1] = cpu_to_le32(nand_address + rest_len - 2);
		ret = ipc_flash_send_receive(ipc_devlink, FLASH_ERASE_START,
					     (u8 *)reg_info, IOSM_MDM_SEND_8,
					     mdm_rsp);
		if (ret)
			goto dl_region_fail;

		ret = ipc_flash_erase_check(ipc_devlink, mdm_rsp);
		if (ret)
			goto dl_region_fail;
	}

	/* Request Flash Set Address */
	ret = ipc_flash_send_receive(ipc_devlink, FLASH_SET_ADDRESS,
				     (u8 *)reg_info, IOSM_MDM_SEND_4, mdm_rsp);
	if (ret)
		goto dl_region_fail;

	/* Request Flash Write Raw Image */
	ret = ipc_flash_send_data(ipc_devlink, IOSM_EBL_DW_PACK_SIZE,
				  FLASH_WRITE_IMAGE_RAW, (u8 *)&rest_len,
				  IOSM_MDM_SEND_4);
	if (ret)
		goto dl_region_fail;

	do {
		raw_len = (rest_len > IOSM_FLS_BUF_SIZE) ? IOSM_FLS_BUF_SIZE :
				rest_len;
		ret = ipc_imem_sys_devlink_write(ipc_devlink, file_ptr,
						 raw_len);
		if (ret) {
			dev_err(ipc_devlink->dev, "Image write failed");
			goto dl_region_fail;
		}
		file_ptr += raw_len;
		rest_len -= raw_len;
	} while (rest_len);

	ret = ipc_flash_receive_data(ipc_devlink, IOSM_EBL_DW_PAYL_SIZE,
				     mdm_rsp);

dl_region_fail:
	return ret;
}

/**
 * ipc_flash_send_fls  - Inject Modem subsystem fls file to device
 * @ipc_devlink:        Pointer to devlink structure
 * @fw:                 FW image
 * @mdm_rsp:            Pointer to modem response buffer
 *
 * Returns:             0 on success and failure value on error
 */
int ipc_flash_send_fls(struct iosm_devlink *ipc_devlink,
		       const struct firmware *fw, u8 *mdm_rsp)
{
	u32 fw_size = fw->size - IOSM_DEVLINK_HDR_SIZE;
	struct iosm_devlink_image *fls_data;
	u16 flash_cmd;
	int ret;

	fls_data = (struct iosm_devlink_image *)fw->data;
	if (ipc_devlink->param.erase_full_flash) {
		ipc_devlink->param.erase_full_flash = false;
		ret = ipc_flash_full_erase(ipc_devlink, mdm_rsp);
		if (ret)
			goto ipc_flash_err;
	}

	/* Request Sec Start */
	if (!fls_data->download_region) {
		ret = ipc_flash_send_receive(ipc_devlink, FLASH_SEC_START,
					     (u8 *)fw->data +
					     IOSM_DEVLINK_HDR_SIZE, fw_size,
					     mdm_rsp);
		if (ret)
			goto ipc_flash_err;
	} else {
		/* Download regions */
		ret = ipc_flash_download_region(ipc_devlink, fw, mdm_rsp);
		if (ret)
			goto ipc_flash_err;

		if (fls_data->last_region) {
			/* Request Sec End */
			flash_cmd = IOSM_MDM_SEND_DATA;
			ret = ipc_flash_send_receive(ipc_devlink, FLASH_SEC_END,
						     (u8 *)&flash_cmd,
						     IOSM_MDM_SEND_2, mdm_rsp);
		}
	}

ipc_flash_err:
	return ret;
}

/**
 * ipc_flash_boot_psi - Inject PSI image
 * @ipc_devlink:        Pointer to devlink structure
 * @fw:                 FW image
 *
 * Returns:             0 on success and failure value on error
 */
int ipc_flash_boot_psi(struct iosm_devlink *ipc_devlink,
		       const struct firmware *fw)
{
	u32 bytes_read, psi_size = fw->size - IOSM_DEVLINK_HDR_SIZE;
	u8 psi_ack_byte[IOSM_PSI_ACK], read_data[2];
	u8 *psi_code;
	int ret;

	dev_dbg(ipc_devlink->dev, "Boot transfer PSI");
	psi_code = kmemdup(fw->data + IOSM_DEVLINK_HDR_SIZE, psi_size,
			   GFP_KERNEL);
	if (!psi_code)
		return -ENOMEM;

	ret = ipc_imem_sys_devlink_write(ipc_devlink, psi_code, psi_size);
	if (ret) {
		dev_err(ipc_devlink->dev, "RPSI Image write failed");
		goto ipc_flash_psi_free;
	}

	ret = ipc_imem_sys_devlink_read(ipc_devlink, read_data,
					IOSM_LER_ACK_SIZE, &bytes_read);
	if (ret) {
		dev_err(ipc_devlink->dev, "ipc_devlink_sio_read ACK failed");
		goto ipc_flash_psi_free;
	}

	if (bytes_read != IOSM_LER_ACK_SIZE) {
		ret = -EINVAL;
		goto ipc_flash_psi_free;
	}

	dev_info(ipc_devlink->dev, "PSI: ack len %u bytes %02x %02x\n",
		 bytes_read, read_data[0], read_data[1]);

	snprintf(psi_ack_byte, sizeof(psi_ack_byte), "%x%x", read_data[0],
		 read_data[1]);
	devlink_flash_update_status_notify(ipc_devlink->devlink_ctx,
					   psi_ack_byte, "PSI ACK", 0, 0);

	if (read_data[0] == 0x00 && read_data[1] == 0xCD) {
		dev_dbg(ipc_devlink->dev, "Coredump detected");
		ret = ipc_coredump_get_list(ipc_devlink,
					    rpsi_cmd_coredump_start);
		if (ret)
			dev_err(ipc_devlink->dev, "Failed to get cd list");
	}

ipc_flash_psi_free:
	kfree(psi_code);
	return ret;
}

/**
 * ipc_flash_boot_ebl  - Inject EBL image
 * @ipc_devlink:        Pointer to devlink structure
 * @fw:                 FW image
 *
 * Returns:             0 on success and failure value on error
 */
int ipc_flash_boot_ebl(struct iosm_devlink *ipc_devlink,
		       const struct firmware *fw, bool nowait)
{
	u32 ebl_size = fw->size - IOSM_DEVLINK_HDR_SIZE;
	u8 read_data[64];
	u32 bytes_read = 0;
	int ret, i;

	if (ipc_mmio_get_exec_stage(ipc_devlink->pcie->imem->mmio) !=
				    IPC_MEM_EXEC_STAGE_PSI) {
		devlink_flash_update_status_notify(ipc_devlink->devlink_ctx,
						   "Invalid execution stage",
						   NULL, 0, 0);
		return -EINVAL;
	}

	dev_info(ipc_devlink->dev, "EBL: start cmd %#x size %u\n",
		 rpsi_cmd_code_ebl, ebl_size);
	{
		struct iosm_rpsi_cmd cmd;

		cmd.param.dword = cpu_to_le32(IOSM_RPSI_LOAD_SIZE);
		cmd.cmd = cpu_to_le16(rpsi_cmd_code_ebl);
		cmd.crc = cmd.param.word[0] ^ cmd.param.word[1] ^ cmd.cmd;
		if (nowait)
			ret = ipc_imem_sys_devlink_write_nowait(ipc_devlink,
								(u8 *)&cmd,
								sizeof(cmd));
		else
			ret = ipc_imem_sys_devlink_write(ipc_devlink,
							 (u8 *)&cmd,
							 sizeof(cmd));
	}
	if (ret) {
		dev_err(ipc_devlink->dev, "Sending rpsi_cmd_code_ebl failed");
		goto ipc_flash_ebl_err;
	}

	for (i = 0; i < (nowait ? 3 : 1); i++) {
		memset(read_data, 0, sizeof(read_data));
		bytes_read = 0;
		ret = ipc_imem_sys_devlink_read(ipc_devlink, read_data,
						sizeof(read_data), &bytes_read);
		dev_info(ipc_devlink->dev,
			 "EBL: start ack %d ret %d len %u: %*phN\n", i, ret,
			 bytes_read, (int)bytes_read, read_data);
		if (!ret && bytes_read)
			break;
		msleep(100);
	}
	if (ret) {
		dev_err(ipc_devlink->dev, "rpsi_cmd_code_ebl read failed");
		goto ipc_flash_ebl_err;
	}

	if (bytes_read >= 8) {
		u32 type, plen;
		u8 *payload;

		memcpy(&type, read_data, 4);
		memcpy(&plen, read_data + 4, 4);
		dev_info(ipc_devlink->dev,
			 "EBL: packet type %#x len %u, reading payload\n",
			 type, plen);
		if (!plen || plen > 4096) {
			ret = -EINVAL;
			goto ipc_flash_ebl_err;
		}
		payload = kmalloc(plen, GFP_KERNEL);
		if (!payload) {
			ret = -ENOMEM;
			goto ipc_flash_ebl_err;
		}
		bytes_read = 0;
		ret = ipc_imem_sys_devlink_read(ipc_devlink, payload, plen,
						&bytes_read);
		dev_info(ipc_devlink->dev,
			 "EBL: payload ret %d len %u: %*phN\n", ret,
			 bytes_read, (int)min_t(u32, bytes_read, 128),
			 payload);
		kfree(payload);
		ret = -EINVAL;
		goto ipc_flash_ebl_err;
	}

	if (nowait)
		ret = ipc_imem_sys_devlink_write_nowait(ipc_devlink,
							(u8 *)&ebl_size,
							sizeof(ebl_size));
	else
		ret = ipc_imem_sys_devlink_write(ipc_devlink, (u8 *)&ebl_size,
						 sizeof(ebl_size));
	if (ret) {
		dev_err(ipc_devlink->dev, "EBL length write failed");
		goto ipc_flash_ebl_err;
	}

	memset(read_data, 0, sizeof(read_data));
	bytes_read = 0;
	ret = ipc_imem_sys_devlink_read(ipc_devlink, read_data,
					sizeof(read_data), &bytes_read);
	dev_info(ipc_devlink->dev, "EBL: length ack ret %d len %u: %*phN\n",
		 ret, bytes_read, (int)bytes_read, read_data);
	if (ret) {
		dev_err(ipc_devlink->dev, "EBL read failed");
		goto ipc_flash_ebl_err;
	}

	if (nowait)
		ret = ipc_imem_sys_devlink_write_nowait(ipc_devlink,
							(u8 *)fw->data +
							IOSM_DEVLINK_HDR_SIZE,
							ebl_size);
	else
		ret = ipc_imem_sys_devlink_write(ipc_devlink,
						 (u8 *)fw->data +
						 IOSM_DEVLINK_HDR_SIZE,
						 ebl_size);
	if (ret) {
		dev_err(ipc_devlink->dev, "EBL data transfer failed");
		goto ipc_flash_ebl_err;
	}

	/* The ICE16 PSI appends one checksum byte: the XOR of every image
	 * byte, sent after the image and not counted in the length word.
	 */
	{
		const u8 *p = fw->data + IOSM_DEVLINK_HDR_SIZE;
		u8 chk = 0;
		u32 k;

		for (k = 0; k < ebl_size; k++)
			chk ^= p[k];
		dev_info(ipc_devlink->dev, "EBL: image xor byte %#x\n", chk);
		if (nowait)
			ret = ipc_imem_sys_devlink_write_nowait(ipc_devlink,
								&chk, 1);
		else
			ret = ipc_imem_sys_devlink_write(ipc_devlink, &chk, 1);
		if (ret) {
			dev_err(ipc_devlink->dev, "EBL xor write failed");
			goto ipc_flash_ebl_err;
		}
	}

	memset(read_data, 0, sizeof(read_data));
	bytes_read = 0;
	ret = ipc_imem_sys_devlink_read(ipc_devlink, read_data,
					sizeof(read_data), &bytes_read);
	dev_info(ipc_devlink->dev, "EBL: data ack ret %d len %u: %*phN\n",
		 ret, bytes_read, (int)bytes_read, read_data);
	if (ret) {
		dev_err(ipc_devlink->dev, "EBL read failed");
		goto ipc_flash_ebl_err;
	}

	ret = ipc_imem_sys_devlink_read(ipc_devlink,
					ipc_devlink->ebl_ctx.m_ebl_resp,
					IOSM_EBL_RSP_SIZE, &bytes_read);
	dev_info(ipc_devlink->dev, "EBL: response ret %d len %u\n",
		 ret, bytes_read);
	if (ret)
		dev_err(ipc_devlink->dev, "EBL response read failed");

ipc_flash_ebl_err:
	return ret;
}

extern bool iosm_probe_ebl_reopen;
extern bool iosm_probe_ktl_stop_ack;
extern bool iosm_probe_ebl_swap;

/* Rewind an RTI boot ring after the PSI leaves secure mode.
 *
 * The PSI may restart its pipe read index at zero when it switches to the
 * post-secure-mode stage.  Clear the stale descriptors, move the host head
 * back to zero and publish it, without touching the CP-owned tail.
 */
static void ipc_flash_ring_rewind(struct iosm_devlink *ipc_devlink,
				  struct ipc_pipe *pipe)
{
	struct iosm_imem *imem = ipc_devlink->pcie->imem;
	struct ipc_protocol_ap_shm *shm;

	if (!pipe->tdr_start || !imem->ipc_protocol)
		return;
	shm = imem->ipc_protocol->p_ap_shm;

	/* Soft rewind: only move the host producer index.  The next write
	 * overwrites TDR[0] and skbr_start[0] atomically enough for the
	 * probe; the stale descriptors are never zeroed while the CP might
	 * still be DMAing them.
	 */
	pipe->old_head = 0;
	pipe->nr_of_queued_entries = 0;
	wmb();
	shm->head_array[pipe->pipe_nr] = 0;
	dev_info(ipc_devlink->dev,
		 "EBL/KTL: soft-rewound pipe %d to index 0 (tail %u)\n",
		 pipe->pipe_nr,
		 le32_to_cpu(shm->tail_array[pipe->pipe_nr]));
}

static int ipc_flash_ebl_start(struct iosm_devlink *ipc_devlink,
			       struct iosm_rpsi_cmd *cmd, int tries)
{
	u8 ack[8];
	u32 bytes_read;
	int i, ret;

	for (i = 0; i < tries; i++) {
		memset(ack, 0, sizeof(ack));
		bytes_read = 0;
		ret = ipc_imem_sys_devlink_write_nowait(ipc_devlink,
							(u8 *)cmd,
							sizeof(*cmd));
		if (ret)
			return ret;
		ret = ipc_imem_sys_devlink_read(ipc_devlink, ack,
						sizeof(ack), &bytes_read);
		dev_info(ipc_devlink->dev,
			 "EBL/KTL: start %d ret %d len %u ack %*phN\n", i,
			 ret, bytes_read, (int)min_t(u32, bytes_read, 8), ack);
		if (!ret && bytes_read == 2 &&
		    (ack[0] | (ack[1] << 8)) == 0xAA00)
			return 0;
		msleep(200);
	}

	return -EIO;
}

/* iPhone RTI boot-stage EBL handshake.
 *
 * From libBBUpdaterDynamic (BBUICE16Programmer::sendEBL):
 *   1. 8-byte RPSI enhanced command 2 (param 0) -> 2-byte reply, 0xAA00
 *   2. 4-byte EBL length                       -> 2-byte reply, 0xCCCC
 *   3. EBL image, then the XOR byte            -> 2-byte reply, byte[1] 0xA5
 */
int ipc_flash_boot_ebl_ktl(struct iosm_devlink *ipc_devlink,
			   const struct firmware *fw)
{
	struct iosm_rpsi_cmd cmd;
	u32 ebl_size = fw->size - IOSM_DEVLINK_HDR_SIZE;
	const u8 *image = fw->data + IOSM_DEVLINK_HDR_SIZE;
	u32 bytes_read, len_le;
	u8 ack[64], chk = 0;
	int ret;
	u32 k;

	if (ipc_mmio_get_exec_stage(ipc_devlink->pcie->imem->mmio) !=
				    IPC_MEM_EXEC_STAGE_PSI)
		return -EINVAL;

	cmd.param.dword = 0;
	cmd.cmd = cpu_to_le16(rpsi_cmd_code_ebl);
	cmd.crc = cpu_to_le16(rpsi_cmd_code_ebl);

	ret = ipc_flash_ebl_start(ipc_devlink, &cmd, 3);
	if (ret) {
		struct ipc_mem_channel *ch = ipc_devlink->devlink_sio.channel;

		dev_info(ipc_devlink->dev,
			 "EBL/KTL: retrying after a UL ring rewind\n");
		ipc_flash_ring_rewind(ipc_devlink, &ch->ul_pipe);
		ret = ipc_flash_ebl_start(ipc_devlink, &cmd, 2);
	}
	if (ret && iosm_probe_ebl_reopen) {
		struct iosm_imem *imem = ipc_devlink->pcie->imem;
		struct ipc_mem_channel *ch = ipc_devlink->devlink_sio.channel;

		dev_info(ipc_devlink->dev,
			 "EBL/KTL: closing and reopening the boot pipes\n");
		ipc_imem_pipe_close(imem, &ch->ul_pipe);
		ipc_imem_pipe_close(imem, &ch->dl_pipe);
		if (ipc_imem_channel_open(imem, ch->channel_id,
					  IPC_HP_CDEV_OPEN))
			ret = ipc_flash_ebl_start(ipc_devlink, &cmd, 2);
	}
	if (ret && iosm_probe_ebl_swap) {
		struct ipc_mem_channel *ch = ipc_devlink->devlink_sio.channel;
		struct ipc_pipe tmp;

		dev_info(ipc_devlink->dev,
			 "EBL/KTL: retrying on the swapped boot pair\n");
		tmp = ch->ul_pipe;
		ch->ul_pipe = ch->dl_pipe;
		ch->dl_pipe = tmp;
		ipc_flash_ring_rewind(ipc_devlink, &ch->ul_pipe);
		ret = ipc_flash_ebl_start(ipc_devlink, &cmd, 2);
	}
	if (ret) {
		dev_err(ipc_devlink->dev, "EBL/KTL: no 0xAA00 start ack\n");
		return -EIO;
	}

	len_le = cpu_to_le32(ebl_size);
	ret = ipc_imem_sys_devlink_write_nowait(ipc_devlink, (u8 *)&len_le,
						sizeof(len_le));
	if (ret)
		return ret;
	memset(ack, 0, sizeof(ack));
	bytes_read = 0;
	ret = ipc_imem_sys_devlink_read(ipc_devlink, ack, sizeof(ack),
					&bytes_read);
	dev_info(ipc_devlink->dev,
		 "EBL/KTL: length %u ret %d len %u ack %*phN\n", ebl_size,
		 ret, bytes_read, (int)min_t(u32, bytes_read, 8), ack);
	if (ret || bytes_read != 2 || (ack[0] | (ack[1] << 8)) != 0xCCCC) {
		dev_err(ipc_devlink->dev, "EBL/KTL: no 0xCCCC length ack\n");
		return -EIO;
	}

	ret = ipc_imem_sys_devlink_write_nowait(ipc_devlink, (u8 *)image,
						ebl_size);
	if (ret)
		return ret;
	for (k = 0; k < ebl_size; k++)
		chk ^= image[k];
	ret = ipc_imem_sys_devlink_write_nowait(ipc_devlink, &chk, 1);
	if (ret)
		return ret;
	dev_info(ipc_devlink->dev, "EBL/KTL: image %u bytes, xor %#x\n",
		 ebl_size, chk);

	memset(ack, 0, sizeof(ack));
	bytes_read = 0;
	ret = ipc_imem_sys_devlink_read(ipc_devlink, ack, sizeof(ack),
					&bytes_read);
	dev_info(ipc_devlink->dev,
		 "EBL/KTL: download ret %d len %u ack %*phN\n", ret,
		 bytes_read, (int)min_t(u32, bytes_read, 8), ack);
	if (ret || bytes_read != 2 || ack[1] != 0xA5) {
		dev_err(ipc_devlink->dev, "EBL/KTL: bad download ack\n");
		return -EIO;
	}

	return 0;
}

static int ipc_flash_ktl_start(struct iosm_devlink *ipc_devlink)
{
	struct iosm_imem *imem = ipc_devlink->pcie->imem;
	struct iosm_rpsi_cmd cmd;
	static u8 ack[65536];
	u32 bytes_read = 0;
	int ret;
	u32 k;

	cmd.param.dword = 0;
	cmd.cmd = cpu_to_le16(rpsi_cmd_code_ebl);
	cmd.crc = cpu_to_le16(rpsi_cmd_code_ebl);
	ret = ipc_imem_sys_devlink_write_nowait(ipc_devlink, (u8 *)&cmd,
						 sizeof(cmd));
	dev_info(ipc_devlink->dev, "EBL/KTL: start cmd %#x ret %d\n",
		 rpsi_cmd_code_ebl, ret);
	if (ret)
		return ret;
	msleep(50);

	for (k = 0; k < 3; k++) {
		int pret = ipc_imem_probe_dl_poll(imem);

		if (pret)
			dev_warn(ipc_devlink->dev,
				 "EBL/KTL: DL poll %u queue ret %d\n", k, pret);
		memset(ack, 0, 8);
		bytes_read = 0;
		ret = ipc_imem_sys_devlink_read(ipc_devlink, ack, sizeof(ack),
						&bytes_read);
		dev_info(ipc_devlink->dev,
			 "EBL/KTL: PSI start %u ret %d len %u ack %*phN\n",
			 k, ret, bytes_read,
			 (int)min_t(u32, bytes_read, 8), ack);
		if (ret) {
			msleep(100);
			continue;
		}
		if (bytes_read >= 2 && (ack[0] | (ack[1] << 8)) == 0xAA00)
			return 0;
	}
	return -EIO;
}

/*
 * PSI-driven EBL load.  The ICE16 PSI's logic_ebl_loader sends 0xAA00
 * first, then expects the 4-byte image length, replies 0xCCCC, receives
 * the image plus its XOR byte, and finally returns the 0xA5 download
 * acknowledgement.  The host sends the 8-byte enhanced command 0x02
 * first; the PSI then answers with 0xAA00.
 */
int ipc_flash_boot_ebl_ktl_read(struct iosm_devlink *ipc_devlink,
				const struct firmware *fw)
{
	u32 ebl_size = fw->size - IOSM_DEVLINK_HDR_SIZE;
	const u8 *image = fw->data + IOSM_DEVLINK_HDR_SIZE;
	u32 bytes_read, len_le;
	static u8 ack[65536];
	u8 chk = 0;
	int ret;
	u32 k;

	if (ipc_mmio_get_exec_stage(ipc_devlink->pcie->imem->mmio) !=
				    IPC_MEM_EXEC_STAGE_PSI)
		return -EINVAL;

	/* Ask the PSI to enter its EBL loader; it answers with 0xAA00. */
	ret = ipc_flash_ktl_start(ipc_devlink);
	if (ret && iosm_probe_ebl_reopen) {
		struct iosm_imem *imem = ipc_devlink->pcie->imem;
		struct ipc_mem_channel *ch = ipc_devlink->devlink_sio.channel;

		dev_info(ipc_devlink->dev,
			 "EBL/KTL: closing and reopening the boot pipes\n");
		ipc_imem_pipe_close(imem, &ch->ul_pipe);
		ipc_imem_pipe_close(imem, &ch->dl_pipe);
		if (ipc_imem_channel_open(imem, ch->channel_id,
					  IPC_HP_CDEV_OPEN)) {
			ret = ipc_flash_ktl_start(ipc_devlink);
			if (ret)
				dev_err(ipc_devlink->dev,
					"EBL/KTL: no 0xAA00 after reopen\n");
		}
	}
	if (ret) {
		dev_err(ipc_devlink->dev, "EBL/KTL: no PSI 0xAA00 start\n");
		return -EIO;
	}

	if (iosm_probe_ktl_stop_ack) {
		dev_info(ipc_devlink->dev,
			 "EBL/KTL: stopping after 0xAA00, before length/image\n");
		return 0;
	}

	len_le = cpu_to_le32(ebl_size);
	ret = ipc_imem_sys_devlink_write_nowait(ipc_devlink, (u8 *)&len_le,
						sizeof(len_le));
	if (ret)
		return ret;

	memset(ack, 0, sizeof(ack));
	bytes_read = 0;
	ret = ipc_imem_sys_devlink_read(ipc_devlink, ack, sizeof(ack),
					&bytes_read);
	dev_info(ipc_devlink->dev,
		 "EBL/KTL: length %u ret %d len %u ack %*phN\n", ebl_size,
		 ret, bytes_read, (int)min_t(u32, bytes_read, 8), ack);
	if (ret || bytes_read < 2 || ack[0] != 0xCC || ack[1] != 0xCC) {
		dev_err(ipc_devlink->dev, "EBL/KTL: no 0xCCCC length ack\n");
		return -EIO;
	}

	ret = ipc_imem_sys_devlink_write_nowait(ipc_devlink, (u8 *)image,
						ebl_size);
	if (ret)
		return ret;
	for (k = 0; k < ebl_size; k++)
		chk ^= image[k];
	ret = ipc_imem_sys_devlink_write_nowait(ipc_devlink, &chk, 1);
	if (ret)
		return ret;
	dev_info(ipc_devlink->dev, "EBL/KTL: image %u bytes, xor %#x\n",
		 ebl_size, chk);

	memset(ack, 0, sizeof(ack));
	bytes_read = 0;
	ret = ipc_imem_sys_devlink_read(ipc_devlink, ack, sizeof(ack),
					&bytes_read);
	dev_info(ipc_devlink->dev,
		 "EBL/KTL: download ret %d len %u ack %*phN\n", ret,
		 bytes_read, (int)min_t(u32, bytes_read, 8), ack);
	if (ret || bytes_read < 2 || ack[1] != 0xA5) {
		dev_err(ipc_devlink->dev, "EBL/KTL: bad download ack\n");
		return -EIO;
	}

	return 0;
}
