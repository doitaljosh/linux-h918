// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm Sensor Manager driver
 *
 * Copyright (c) 2021-2025, Yassine Oudjana <y.oudjana@protonmail.com>
 */

#include <linux/iio/buffer.h>
#include <linux/iio/common/qcom_smgr.h>
#include <linux/iio/iio.h>
#include <linux/iio/kfifo_buf.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/remoteproc/qcom_rproc.h>
#include <linux/soc/qcom/qmi.h>
#include <linux/mutex.h>
#include <linux/qrtr.h>
#include <linux/types.h>
#include <net/sock.h>

#include "qmi/qmi_sns_smgr.h"



#define SMGR_TICKS_PER_SECOND		32768
#define SMGR_REPORT_RATE_HZ		(SMGR_TICKS_PER_SECOND * 2)
#define SMGR_VALUE_DECIMAL_OFFSET	16

static int qcom_smgr_request_all_sensor_info(struct qcom_smgr *smgr,
					     struct qcom_smgr_sensor **sensors)
{
	struct sns_smgr_all_sensor_info_resp resp = {};
	struct qmi_txn txn;
	u8 i;
	int ret;

	dev_dbg(smgr->dev, "Getting available sensors\n");

	ret = qmi_txn_init(&smgr->sns_smgr_hdl, &txn,
			   sns_smgr_all_sensor_info_resp_ei, &resp);
	if (ret < 0) {
		dev_err(smgr->dev, "Failed to initialize QMI TXN: %d\n", ret);
		return ret;
	}

	ret = qmi_send_request(&smgr->sns_smgr_hdl, &smgr->sns_smgr_info, &txn,
			       SNS_SMGR_ALL_SENSOR_INFO_MSG_ID,
			       SNS_SMGR_ALL_SENSOR_INFO_REQ_MAX_LEN, NULL,
			       NULL);
	if (ret) {
		dev_err(smgr->dev,
			"Failed to send available sensors request: %d\n", ret);
		qmi_txn_cancel(&txn);
		return ret;
	}

	ret = qmi_txn_wait(&txn, 5 * HZ);
	if (ret < 0)
		return ret;

	/* Check the response */
	if (resp.result) {
		dev_err(smgr->dev, "Available sensors request failed: 0x%x\n",
			resp.result);
		return -EREMOTEIO;
	}

	*sensors = devm_kzalloc(smgr->dev,
				sizeof(struct qcom_smgr_sensor) * resp.item_len,
				GFP_KERNEL);

	if (!*sensors)
		return -ENOMEM;

	for (i = 0; i < resp.item_len; ++i) {
		(*sensors)[i].id = resp.items[i].id;
		(*sensors)[i].type =
			sns_smgr_sensor_type_from_str(resp.items[i].type);
	}

	return resp.item_len;
}

static int qcom_smgr_request_single_sensor_info(struct qcom_smgr *smgr,
						struct qcom_smgr_sensor *sensor)
{
	struct sns_smgr_single_sensor_info_req req = {
		.sensor_id = sensor->id,
	};
	struct sns_smgr_single_sensor_info_resp resp = {};
	struct qmi_txn txn;
	u8 i;
	int ret;

	dev_vdbg(smgr->dev, "Getting single sensor info for ID 0x%02x\n",
		 sensor->id);

	ret = qmi_txn_init(&smgr->sns_smgr_hdl, &txn,
			   sns_smgr_single_sensor_info_resp_ei, &resp);
	if (ret < 0) {
		dev_err(smgr->dev, "Failed to initialize QMI transaction: %d\n",
			ret);
		return ret;
	}

	ret = qmi_send_request(&smgr->sns_smgr_hdl, &smgr->sns_smgr_info, &txn,
			       SNS_SMGR_SINGLE_SENSOR_INFO_MSG_ID,
			       SNS_SMGR_SINGLE_SENSOR_INFO_REQ_MAX_LEN,
			       sns_smgr_single_sensor_info_req_ei, &req);
	if (ret < 0) {
		dev_err(smgr->dev, "Failed to send sensor data request: %d\n",
			ret);
		qmi_txn_cancel(&txn);
		return ret;
	}

	ret = qmi_txn_wait(&txn, 5 * HZ);
	if (ret < 0)
		return ret;

	/* Check the response */
	if (resp.result) {
		dev_err(smgr->dev, "Single sensor info request failed: 0x%x\n",
			resp.result);
		return -EREMOTEIO;
	}

	sensor->data_type_count = resp.data_type_len;
	sensor->data_types =
		devm_kzalloc(smgr->dev,
			     sizeof(struct qcom_smgr_data_type_item) *
				     sensor->data_type_count,
			     GFP_KERNEL);
	if (!sensor->data_types)
		return -ENOMEM;

	for (i = 0; i < sensor->data_type_count; ++i) {
		sensor->data_types[i].name = devm_kstrdup_const(
			smgr->dev, resp.data_types[i].name, GFP_KERNEL);
		sensor->data_types[i].vendor = devm_kstrdup_const(
			smgr->dev, resp.data_types[i].vendor, GFP_KERNEL);

		sensor->data_types[i].range = resp.data_types[i].range;

		sensor->data_types[i].native_sample_rate_count =
			resp.native_sample_rates[i].rate_count;
		if (sensor->data_types[i].native_sample_rate_count) {
			sensor->data_types[i]
				.native_sample_rates = devm_kmemdup_array(
				smgr->dev, resp.native_sample_rates[i].rates,
				sensor->data_types[i].native_sample_rate_count,
				sizeof(u16), GFP_KERNEL);
			if (!sensor->data_types[i].native_sample_rates)
				return -ENOMEM;
		}

		sensor->data_types[i].max_sample_rate =
			resp.data_types[i].max_sample_rate_hz;
	}

	return 0;
}

static int qcom_smgr_request_buffering(struct qcom_smgr *smgr,
				       struct qcom_smgr_sensor *sensor,
				       bool enable)
{
	struct sns_smgr_buffering_req req = {
		/*
		 * Reuse sensor ID as a report ID to avoid having to keep track
		 * of a separate set of IDs
		 */
		.report_id = sensor->id,
		.notify_suspend_valid = false
	};
	struct sns_smgr_buffering_resp resp = {};
	struct qmi_txn txn;
	u16 sample_rate = 0;
	int ret;

	if (enable) {
		req.action = SNS_SMGR_BUFFERING_ACTION_ADD;

		/*
		 * Report rate and sample rate can be configured separately.
		 * The former is the rate at which buffering report indications
		 * are sent, while the latter is the actual sample rate of the
		 * sensor. If report rate is set lower than sample rate,
		 * multiple samples can be bundled and sent in one report.
		 * A report cannot have 0 samples, therefore report rate cannot
		 * be higher than sample rate.
		 *
		 * Fow now we default to the maximum sample rate and set the
		 * report rate such that every report contains only 1 sample.
		 * This gives us the lowest latency.
		 */
		sample_rate = sensor->data_types[0].cur_sample_rate;
		if (!sample_rate || sample_rate > sensor->data_types[0].max_sample_rate)
			return -EINVAL;

		req.report_rate = sample_rate * SMGR_REPORT_RATE_HZ;

		req.item_len = 1;
		req.items[0].sensor_id = sensor->id;
		req.items[0].data_type = SNS_SMGR_DATA_TYPE_PRIMARY;

		req.items[0].sampling_rate = sample_rate;

		/*
		 * Unknown fields set to values frequently seen in dumps and
		 * known to be working (although many different random values
		 * appear to not cause any trouble).
		 */
		req.items[0].val1 = 3;
		req.items[0].val2 = 1;
	} else
		req.action = SNS_SMGR_BUFFERING_ACTION_DELETE;

	ret = qmi_txn_init(&smgr->sns_smgr_hdl, &txn,
			   sns_smgr_buffering_resp_ei, &resp);
	if (ret < 0) {
		dev_err(smgr->dev, "Failed to initialize QMI TXN: %d\n", ret);
		return ret;
	}

	ret = qmi_send_request(&smgr->sns_smgr_hdl, &smgr->sns_smgr_info, &txn,
			       SNS_SMGR_BUFFERING_MSG_ID,
			       SNS_SMGR_BUFFERING_REQ_MAX_LEN,
			       sns_smgr_buffering_req_ei, &req);
	if (ret < 0) {
		dev_err(smgr->dev, "Failed to send buffering request: %d\n",
			ret);
		qmi_txn_cancel(&txn);
		return ret;
	}

	ret = qmi_txn_wait(&txn, 5 * HZ);
	if (ret < 0)
		return ret;

	/* Check the response */
	if (resp.result) {
		dev_err(smgr->dev, "Buffering request failed: 0x%x\n",
			resp.result);
		return -EREMOTEIO;
	}

	/* Keep track of requested sample rate */
	if (enable)
		sensor->data_types[0].cur_sample_rate = sample_rate;

	return 0;
}

static void smgr_buffering_report_locked(struct qmi_handle *hdl,
					       struct sockaddr_qrtr *sq,
					       struct qmi_txn *txn,
					       const void *data)
{
	struct qcom_smgr *smgr =
		container_of(hdl, struct qcom_smgr, sns_smgr_hdl);
	const struct sns_smgr_buffering_report_ind *ind = data;
	struct qcom_smgr_sensor *sensor;
	struct qcom_smgr_iio_data iio_data = {};
	int temp;
	u8 i, j;

	for (i = 0; i < smgr->sensor_count; ++i) {
		sensor = &smgr->sensors[i];

		/* Find sensor matching report */
		if (sensor->id == ind->report_id)
			break;
	}

	if (i == smgr->sensor_count) {
		dev_warn_ratelimited(smgr->dev,
			"Received buffering report with unknown ID: %02x",
			ind->report_id);
		return;
	}

	if (!sensor->iio_dev || !ind->samples_len)
		return;

	/*
	 * Construct data to be passed to IIO. Since we are matching report rate
	 * with sample rate, we only get a single sample in every report.
	 */
	for (j = 0; j < ARRAY_SIZE(ind->samples[0].values); ++j)
		iio_data.values[j] = ind->samples[0].values[j];

	/*
	 * SMGR reports sensor data in 32-bit fixed-point values, with 16 bits
	 * holding the integer part and the other 16 bits holding the numerator
	 * of a fraction with the denominator 2**16.
	 *
	 * Proximity sensor values are reported differently from other sensors.
	 * The value reported is a boolean (0 or 1, still in the same fixed-point
	 * format) where 1 means the sensor is activated, i.e. something is
	 * within its range. Use the reported range to pass an actual distance
	 * value to IIO. We pass the sensor range when nothing is within range
	 * (sensor maxed out) and 0 when something is within range (assume
	 * sensor is covered).
	 */
	if (sensor->type == SNS_SMGR_SENSOR_TYPE_PROX_LIGHT) {
		temp = le32_to_cpu(iio_data.values[0]);
		temp >>= SMGR_VALUE_DECIMAL_OFFSET;
		temp = ~temp & 1;
		temp *= sensor->data_types[0].range;
		iio_data.values[0] = cpu_to_le32(temp);
	}

	iio_push_to_buffers_with_timestamp(sensor->iio_dev, &iio_data,
					   iio_get_time_ns(sensor->iio_dev));
}

static void qcom_smgr_buffering_report_handler(struct qmi_handle *hdl,
			struct sockaddr_qrtr *sq, struct qmi_txn *txn,
			const void *data)
{
	struct qcom_smgr *smgr = container_of(hdl, struct qcom_smgr, sns_smgr_hdl);

	if (sq->sq_node != smgr->sns_smgr_info.sq_node ||
	    sq->sq_port != smgr->sns_smgr_info.sq_port)
		return;
	mutex_lock(&smgr->report_lock);
	if (smgr->reports_enabled)
		smgr_buffering_report_locked(hdl, sq, txn, data);
	mutex_unlock(&smgr->report_lock);
}

static void smgr_disable_reports(void *data)
{
	struct qcom_smgr *smgr = data;

	mutex_lock(&smgr->report_lock);
	smgr->reports_enabled = false;
	mutex_unlock(&smgr->report_lock);
}

static const struct qmi_msg_handler qcom_smgr_msg_handlers[] = {
	{
		.type = QMI_INDICATION,
		.msg_id = SNS_SMGR_BUFFERING_REPORT_MSG_ID,
		.ei = sns_smgr_buffering_report_ind_ei,
		.decoded_size = sizeof(struct sns_smgr_buffering_report_ind),
		.fn = qcom_smgr_buffering_report_handler,
	},
	{ }
};

static int qcom_smgr_sensor_postenable(struct iio_dev *iio_dev)
{
	struct qcom_smgr *smgr = dev_get_drvdata(iio_dev->dev.parent);
	struct qcom_smgr_iio_priv *priv = iio_priv(iio_dev);
	struct qcom_smgr_sensor *sensor = priv->sensor;

	return qcom_smgr_request_buffering(smgr, sensor, true);
}

static int qcom_smgr_sensor_predisable(struct iio_dev *iio_dev)
{
	struct qcom_smgr *smgr = dev_get_drvdata(iio_dev->dev.parent);
	struct qcom_smgr_iio_priv *priv = iio_priv(iio_dev);
	struct qcom_smgr_sensor *sensor = priv->sensor;

	dev_info(smgr->dev, "disable buffering %02x\n", sensor->id);
	return qcom_smgr_request_buffering(smgr, sensor, false);
}

static const struct iio_buffer_setup_ops qcom_smgr_buffer_ops = {
	.postenable = &qcom_smgr_sensor_postenable,
	.predisable = &qcom_smgr_sensor_predisable
};

/* SMGR reports values for 3-axis sensors in north-east-down coordinates */
static const struct iio_mount_matrix qcom_smgr_iio_mount_matrix = {
	.rotation = {
		"0", "-1", "0",
		"-1", "0", "0",
		"0", "0", "1"
	}
};

static const struct iio_mount_matrix *
qcom_smgr_iio_get_mount_matrix(const struct iio_dev *iio_dev,
			       const struct iio_chan_spec *chan)
{
	return &qcom_smgr_iio_mount_matrix;
}

static const struct iio_chan_spec_ext_info qcom_smgr_iio_ext_info[] = {
	IIO_MOUNT_MATRIX(IIO_SHARED_BY_DIR, qcom_smgr_iio_get_mount_matrix),
	{ }
};

static int qcom_smgr_iio_read_raw(struct iio_dev *iio_dev,
				  struct iio_chan_spec const *chan, int *val,
				  int *val2, long mask)
{
	struct qcom_smgr_iio_priv *priv = iio_priv(iio_dev);

	switch (mask) {
	case IIO_CHAN_INFO_SAMP_FREQ:
		*val = priv->sensor->data_types[0].cur_sample_rate;
		return IIO_VAL_INT;
	case IIO_CHAN_INFO_SCALE:
		*val = 1;
		*val2 = 1 << SMGR_VALUE_DECIMAL_OFFSET;
		return IIO_VAL_FRACTIONAL;
	default:
		return -EINVAL;
	}
}

static int qcom_smgr_iio_write_raw(struct iio_dev *iio_dev,
				   struct iio_chan_spec const *chan, int val,
				   int val2, long mask)
{
	struct qcom_smgr_iio_priv *priv = iio_priv(iio_dev);

	switch (mask) {
	case IIO_CHAN_INFO_SAMP_FREQ:
		if (val2 || val < 1 || val > priv->sensor->data_types[0].max_sample_rate)
			return -EINVAL;
		if (!iio_device_claim_direct(iio_dev))
			return -EBUSY;

		priv->sensor->data_types[0].cur_sample_rate = val;

		iio_device_release_direct(iio_dev);
		return 0;
	default:
		return -EINVAL;
	}
}

static int qcom_smgr_iio_read_avail(struct iio_dev *iio_dev,
				    struct iio_chan_spec const *chan,
				    const int **vals, int *type, int *length,
				    long mask)
{
	struct qcom_smgr_iio_priv *priv = iio_priv(iio_dev);

	switch (mask) {
	case IIO_CHAN_INFO_SAMP_FREQ:
		*type = IIO_VAL_INT;
		*vals = priv->samp_freq_vals;
		*length = ARRAY_SIZE(priv->samp_freq_vals);
		return IIO_AVAIL_RANGE;
	default:
		return -EINVAL;
	}
}

static const struct iio_info qcom_smgr_iio_info = {
	.read_raw = qcom_smgr_iio_read_raw,
	.write_raw = qcom_smgr_iio_write_raw,
	.read_avail = qcom_smgr_iio_read_avail,
};

static const struct iio_chan_spec qcom_smgr_accel_iio_channels[] = {
	{
		.type = IIO_ACCEL,
		.modified = true,
		.channel2 = IIO_MOD_X,
		.scan_index = 0,
		.scan_type = {
			.sign = 's',
			.realbits = 32,
			.storagebits = 32,
			.endianness = IIO_LE,
		},
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE) |
					    BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.ext_info = qcom_smgr_iio_ext_info
	},
	{
		.type = IIO_ACCEL,
		.modified = true,
		.channel2 = IIO_MOD_Y,
		.scan_index = 1,
		.scan_type = {
			.sign = 's',
			.realbits = 32,
			.storagebits = 32,
			.endianness = IIO_LE,
		},
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE) |
					    BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.ext_info = qcom_smgr_iio_ext_info
	},
	{
		.type = IIO_ACCEL,
		.modified = true,
		.channel2 = IIO_MOD_Z,
		.scan_index = 2,
		.scan_type = {
			.sign = 's',
			.realbits = 32,
			.storagebits = 32,
			.endianness = IIO_LE,
		},
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE) |
					    BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.ext_info = qcom_smgr_iio_ext_info
	},
	IIO_CHAN_SOFT_TIMESTAMP(3)
};

static const struct iio_chan_spec qcom_smgr_gyro_iio_channels[] = {
	{
		.type = IIO_ANGL_VEL,
		.modified = true,
		.channel2 = IIO_MOD_X,
		.scan_index = 0,
		.scan_type = {
			.sign = 's',
			.realbits = 32,
			.storagebits = 32,
			.endianness = IIO_LE,
		},
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE) |
					    BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.ext_info = qcom_smgr_iio_ext_info
	},
	{
		.type = IIO_ANGL_VEL,
		.modified = true,
		.channel2 = IIO_MOD_Y,
		.scan_index = 1,
		.scan_type = {
			.sign = 's',
			.realbits = 32,
			.storagebits = 32,
			.endianness = IIO_LE,
		},
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE) |
					    BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.ext_info = qcom_smgr_iio_ext_info
	},
	{
		.type = IIO_ANGL_VEL,
		.modified = true,
		.channel2 = IIO_MOD_Z,
		.scan_index = 2,
		.scan_type = {
			.sign = 's',
			.realbits = 32,
			.storagebits = 32,
			.endianness = IIO_LE,
		},
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE) |
					    BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.ext_info = qcom_smgr_iio_ext_info
	},
	IIO_CHAN_SOFT_TIMESTAMP(3)
};

static const struct iio_chan_spec qcom_smgr_mag_iio_channels[] = {
	{
		.type = IIO_MAGN,
		.modified = true,
		.channel2 = IIO_MOD_X,
		.scan_index = 0,
		.scan_type = {
			.sign = 's',
			.realbits = 32,
			.storagebits = 32,
			.endianness = IIO_LE,
		},
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE) |
					    BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.ext_info = qcom_smgr_iio_ext_info
	},
	{
		.type = IIO_MAGN,
		.modified = true,
		.channel2 = IIO_MOD_Y,
		.scan_index = 1,
		.scan_type = {
			.sign = 's',
			.realbits = 32,
			.storagebits = 32,
			.endianness = IIO_LE,
		},
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE) |
					    BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.ext_info = qcom_smgr_iio_ext_info
	},
	{
		.type = IIO_MAGN,
		.modified = true,
		.channel2 = IIO_MOD_Z,
		.scan_index = 2,
		.scan_type = {
			.sign = 's',
			.realbits = 32,
			.storagebits = 32,
			.endianness = IIO_LE,
		},
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE) |
					    BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.ext_info = qcom_smgr_iio_ext_info
	},
	IIO_CHAN_SOFT_TIMESTAMP(3)
};

static const struct iio_chan_spec qcom_smgr_prox_iio_channels[] = {
	{
		.type = IIO_PROXIMITY,
		.scan_index = 0,
		.scan_type = {
			.sign = 'u',
			.realbits = 32,
			.storagebits = 32,
			.endianness = IIO_LE,
		},
		.info_mask_separate = BIT(IIO_CHAN_INFO_SCALE) |
				      BIT(IIO_CHAN_INFO_SAMP_FREQ)
	},
	IIO_CHAN_SOFT_TIMESTAMP(1),
};

static const struct iio_chan_spec qcom_smgr_pressure_iio_channels[] = {
	{
		.type = IIO_PRESSURE,
		.scan_index = 0,
		.scan_type = {
			.sign = 'u',
			.realbits = 32,
			.storagebits = 32,
			.endianness = IIO_LE,
		},
		.info_mask_separate = BIT(IIO_CHAN_INFO_SCALE) |
				      BIT(IIO_CHAN_INFO_SAMP_FREQ)
	},
	IIO_CHAN_SOFT_TIMESTAMP(1)
};

static const char *const qcom_smgr_sensor_type_device_names[] = {
	[SNS_SMGR_SENSOR_TYPE_ACCEL] = "qcom-smgr-accel",
	[SNS_SMGR_SENSOR_TYPE_GYRO] = "qcom-smgr-gyro",
	[SNS_SMGR_SENSOR_TYPE_MAG] = "qcom-smgr-mag",
	[SNS_SMGR_SENSOR_TYPE_PROX_LIGHT] = "qcom-smgr-prox-light",
	[SNS_SMGR_SENSOR_TYPE_PRESSURE] = "qcom-smgr-pressure",
	[SNS_SMGR_SENSOR_TYPE_HALL_EFFECT] = "qcom-smgr-hall-effect"
};

static const struct iio_chan_spec *const qcom_smgr_sensor_type_iio_channels[] = {
	[SNS_SMGR_SENSOR_TYPE_ACCEL] = qcom_smgr_accel_iio_channels,
	[SNS_SMGR_SENSOR_TYPE_GYRO] = qcom_smgr_gyro_iio_channels,
	[SNS_SMGR_SENSOR_TYPE_MAG] = qcom_smgr_mag_iio_channels,
	[SNS_SMGR_SENSOR_TYPE_PROX_LIGHT] = qcom_smgr_prox_iio_channels,
	[SNS_SMGR_SENSOR_TYPE_PRESSURE] = qcom_smgr_pressure_iio_channels,
	[SNS_SMGR_SENSOR_TYPE_HALL_EFFECT] = NULL /* Unsupported */
};

static const size_t qcom_smgr_sensor_type_num_channels[] = {
	[SNS_SMGR_SENSOR_TYPE_ACCEL] = ARRAY_SIZE(qcom_smgr_accel_iio_channels),
	[SNS_SMGR_SENSOR_TYPE_GYRO] = ARRAY_SIZE(qcom_smgr_gyro_iio_channels),
	[SNS_SMGR_SENSOR_TYPE_MAG] = ARRAY_SIZE(qcom_smgr_mag_iio_channels),
	[SNS_SMGR_SENSOR_TYPE_PROX_LIGHT] = ARRAY_SIZE(qcom_smgr_prox_iio_channels),
	[SNS_SMGR_SENSOR_TYPE_PRESSURE] = ARRAY_SIZE(qcom_smgr_pressure_iio_channels)
};

static const unsigned long smgr_scan_xyz[] = { 0x7, 0 };
static const unsigned long smgr_scan_single[] = { 0x1, 0 };

static int qcom_smgr_register_sensor(struct qcom_smgr *smgr,
				     struct qcom_smgr_sensor *sensor)
{
	struct iio_dev *iio_dev;
	struct qcom_smgr_iio_priv *priv;
	int ret;

	iio_dev = devm_iio_device_alloc(smgr->dev, sizeof(*priv));
	if (!iio_dev)
		return -ENOMEM;

	priv = iio_priv(iio_dev);
	priv->sensor = sensor;

	priv->samp_freq_vals[0] = 1;
	priv->samp_freq_vals[1] = 1;
	priv->samp_freq_vals[2] = priv->sensor->data_types[0].max_sample_rate;

	iio_dev->name = qcom_smgr_sensor_type_device_names[sensor->type];
	iio_dev->info = &qcom_smgr_iio_info;
	iio_dev->channels = qcom_smgr_sensor_type_iio_channels[sensor->type];
	iio_dev->num_channels = qcom_smgr_sensor_type_num_channels[sensor->type];

	iio_dev->available_scan_masks = iio_dev->num_channels == 4 ?
		smgr_scan_xyz : smgr_scan_single;
	sensor->iio_dev = iio_dev;

	ret = devm_iio_kfifo_buffer_setup(smgr->dev, iio_dev,
					  &qcom_smgr_buffer_ops);
	if (ret) {
		dev_err(smgr->dev, "Failed to setup buffer: %pe\n",
			ERR_PTR(ret));
		return ret;
	}

	ret = devm_iio_device_register(smgr->dev, iio_dev);
	if (ret) {
		dev_err(smgr->dev, "Failed to register IIO device: %pe\n",
			ERR_PTR(ret));
		return ret;
	}

	return 0;
}

static int qcom_smgr_probe(struct platform_device *pdev)
{
	struct qcom_smgr *smgr;
	int i, j;
	int ret;

	smgr = devm_kzalloc(&pdev->dev, sizeof(*smgr), GFP_KERNEL);
	if (!smgr)
		return -ENOMEM;

	smgr->dev = &pdev->dev;

	smgr->sns_smgr_info = *(struct sockaddr_qrtr *)dev_get_platdata(&pdev->dev);
	mutex_init(&smgr->report_lock);

	dev_set_drvdata(&pdev->dev, smgr);

	ret = qmi_handle_init(&smgr->sns_smgr_hdl,
			      SNS_SMGR_RX_MAX_LEN, NULL,
			      qcom_smgr_msg_handlers);
	if (ret < 0)
		return dev_err_probe(smgr->dev, ret,
			"Failed to initialize sensor manager handle\n");

	ret = devm_add_action_or_reset(smgr->dev,
				       (void(*)(void *))qmi_handle_release,
				       &smgr->sns_smgr_hdl);
	if (ret)
		return ret;

	ret = qcom_smgr_request_all_sensor_info(smgr, &smgr->sensors);
	if (ret < 0)
		return dev_err_probe(smgr->dev, ret,
			"Failed to get available sensors\n");

	smgr->sensor_count = ret;

	/* Get primary and secondary sensors from each sensor ID */
	for (i = 0; i < smgr->sensor_count; i++) {
		ret = qcom_smgr_request_single_sensor_info(smgr,
							   &smgr->sensors[i]);
		if (ret < 0)
			return dev_err_probe(smgr->dev, ret,
				"Failed to get sensors from ID 0x%02x\n",
				smgr->sensors[i].id);

		for (j = 0; j < smgr->sensors[i].data_type_count; j++) {
			/* Default to maximum sample rate */
			smgr->sensors[i].data_types[j].cur_sample_rate =
				min_t(u16, 20, smgr->sensors[i].data_types[j].max_sample_rate);

			dev_info(smgr->dev, "0x%02x,%d: %s %s\n",
				smgr->sensors[i].id, j,
				smgr->sensors[i].data_types[j].vendor,
				smgr->sensors[i].data_types[j].name);
		}

		/* Skip if sensor type is not supported */
		if (smgr->sensors[i].type == SNS_SMGR_SENSOR_TYPE_UNKNOWN ||
		    smgr->sensors[i].type >= ARRAY_SIZE(qcom_smgr_sensor_type_iio_channels) ||
		    !qcom_smgr_sensor_type_iio_channels[smgr->sensors[i].type] ||
		    !smgr->sensors[i].data_type_count ||
		    !smgr->sensors[i].data_types[0].max_sample_rate)
			continue;

		ret = qcom_smgr_register_sensor(smgr, &smgr->sensors[i]);
		if (ret)
			return dev_err_probe(smgr->dev, ret,
				"Failed to register sensor 0x%02x\n",
				smgr->sensors[i].id);
	}

	ret = devm_add_action_or_reset(smgr->dev, smgr_disable_reports, smgr);
	if (ret)
		return ret;
	mutex_lock(&smgr->report_lock);
	smgr->reports_enabled = true;
	mutex_unlock(&smgr->report_lock);
	return 0;
}

static struct platform_driver qcom_smgr_driver = {
	.probe = qcom_smgr_probe,
	.driver = {
		.name = "qcom-smgr-qmi",
	},
};

static struct qmi_handle smgr_lookup;

static int smgr_new_server(struct qmi_handle *qmi, struct qmi_service *svc)
{
	struct sockaddr_qrtr addr = {
		.sq_family = AF_QIPCRTR,
		.sq_node = svc->node,
		.sq_port = svc->port,
	};
	struct platform_device *pdev;

	if (svc->service != SNS_SMGR_QMI_SVC_ID || svc->version != 1 ||
	    svc->instance != 50)
		return -ENODEV;

	pdev = platform_device_register_data(NULL, "qcom-smgr-qmi",
			PLATFORM_DEVID_AUTO, &addr, sizeof(addr));
	if (IS_ERR(pdev))
		return PTR_ERR(pdev);
	svc->priv = pdev;
	pr_info("qcom-smgr: discovered service %u:%u at %u:%u\n",
		svc->version, svc->instance, svc->node, svc->port);
	return 0;
}

static void smgr_del_server(struct qmi_handle *qmi, struct qmi_service *svc)
{
	platform_device_unregister(svc->priv);
}

static const struct qmi_ops smgr_lookup_ops = {
	.new_server = smgr_new_server,
	.del_server = smgr_del_server,
};

static int __init qcom_smgr_init(void)
{
	int ret;

	ret = platform_driver_register(&qcom_smgr_driver);
	if (ret)
		return ret;
	ret = qmi_handle_init(&smgr_lookup, 0, &smgr_lookup_ops, NULL);
	if (ret)
		goto err_driver;
	ret = qmi_add_lookup(&smgr_lookup, SNS_SMGR_QMI_SVC_ID, 1, 50);
	if (ret)
		goto err_qmi;
	pr_info("qcom-smgr: looking up service 256:1:50\n");
	return 0;
err_qmi:
	qmi_handle_release(&smgr_lookup);
err_driver:
	platform_driver_unregister(&qcom_smgr_driver);
	return ret;
}
module_init(qcom_smgr_init);

static void __exit qcom_smgr_exit(void)
{
	qmi_handle_release(&smgr_lookup);
	platform_driver_unregister(&qcom_smgr_driver);
}
module_exit(qcom_smgr_exit);

MODULE_AUTHOR("Yassine Oudjana <y.oudjana@protonmail.com>");
MODULE_DESCRIPTION("Qualcomm Sensor Manager driver");
MODULE_LICENSE("GPL");
