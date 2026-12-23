// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2025 Otto Pflüger
 */

#include <linux/arm-smccc.h>
#include <linux/cpufreq.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>

#define SPRD_CPUFREQ_MIN_TEMPERATURE	(-274)

#define SPRD_SIP_SVC_DVFS_REV						\
	(ARM_SMCCC_CALL_VAL(ARM_SMCCC_FAST_CALL,			\
			    ARM_SMCCC_SMC_32,				\
			    ARM_SMCCC_OWNER_SIP,			\
			    0x0600))

#define SPRD_SIP_SVC_DVFS_ENABLE					\
	(ARM_SMCCC_CALL_VAL(ARM_SMCCC_FAST_CALL,			\
			    ARM_SMCCC_SMC_32,				\
			    ARM_SMCCC_OWNER_SIP,			\
			    0x0601))

#define SPRD_SIP_SVC_DVFS_TABLE_UPDATE					\
	(ARM_SMCCC_CALL_VAL(ARM_SMCCC_FAST_CALL,			\
			    ARM_SMCCC_SMC_32,				\
			    ARM_SMCCC_OWNER_SIP,			\
			    0x0602))

#define SPRD_SIP_SVC_DVFS_STEP_SET					\
	(ARM_SMCCC_CALL_VAL(ARM_SMCCC_FAST_CALL,			\
			    ARM_SMCCC_SMC_32,				\
			    ARM_SMCCC_OWNER_SIP,			\
			    0x0603))

#define SPRD_SIP_SVC_DVFS_MARGIN_SET					\
	(ARM_SMCCC_CALL_VAL(ARM_SMCCC_FAST_CALL,			\
			    ARM_SMCCC_SMC_32,				\
			    ARM_SMCCC_OWNER_SIP,			\
			    0x0604))

#define SPRD_SIP_SVC_DVFS_FREQ_SET					\
	(ARM_SMCCC_CALL_VAL(ARM_SMCCC_FAST_CALL,			\
			    ARM_SMCCC_SMC_32,				\
			    ARM_SMCCC_OWNER_SIP,			\
			    0x0605))

#define SPRD_SIP_SVC_DVFS_FREQ_GET					\
	(ARM_SMCCC_CALL_VAL(ARM_SMCCC_FAST_CALL,			\
			    ARM_SMCCC_SMC_32,				\
			    ARM_SMCCC_OWNER_SIP,			\
			    0x0606))

#define SPRD_SIP_SVC_DVFS_PAIR_GET					\
	(ARM_SMCCC_CALL_VAL(ARM_SMCCC_FAST_CALL,			\
			    ARM_SMCCC_SMC_32,				\
			    ARM_SMCCC_OWNER_SIP,			\
			    0x0607))

#define SPRD_SIP_SVC_DVFS_PMIC_SET					\
	(ARM_SMCCC_CALL_VAL(ARM_SMCCC_FAST_CALL,			\
			    ARM_SMCCC_SMC_32,				\
			    ARM_SMCCC_OWNER_SIP,			\
			    0x0608))

#define SPRD_SIP_SVC_DVFS_BIN_SET					\
	(ARM_SMCCC_CALL_VAL(ARM_SMCCC_FAST_CALL,			\
			    ARM_SMCCC_SMC_32,				\
			    ARM_SMCCC_OWNER_SIP,			\
			    0x0609))

#define SPRD_SIP_SVC_DVFS_VERSION_SET					\
	(ARM_SMCCC_CALL_VAL(ARM_SMCCC_FAST_CALL,			\
			    ARM_SMCCC_SMC_32,				\
			    ARM_SMCCC_OWNER_SIP,			\
			    0x060a))

#define SPRD_SIP_SVC_DVFS_INIT						\
	(ARM_SMCCC_CALL_VAL(ARM_SMCCC_FAST_CALL,			\
			    ARM_SMCCC_SMC_32,				\
			    ARM_SMCCC_OWNER_SIP,			\
			    0x060b))

#define SPRD_SIP_SVC_DVFS_DEBUG_INIT					\
	(ARM_SMCCC_CALL_VAL(ARM_SMCCC_FAST_CALL,			\
			    ARM_SMCCC_SMC_32,				\
			    ARM_SMCCC_OWNER_SIP,			\
			    0x060c))

static bool p30_enable = true;
module_param(p30_enable, bool, 0600);

/* P5Y6 shares SC2730 DCDC_GPU between cluster1 (CPU6/7) and the Mali GPU.
 * Serialize cluster1 ATF DVFS calls with panfrost so GPU >= 768 MHz keeps the
 * rail >= 821.875 mV (index 4) without Linux SPI overwriting ATF voltage state.
 */
static DEFINE_MUTEX(p30_cpu1_lock);
static unsigned int p30_cpu1_req_idx;
static unsigned int p30_gpu_min_cpu1_idx;
static unsigned int p30_cpu1_max_idx;
static bool p30_cpu1_ready;

int p30_cpu1_set_gpu_min_index(unsigned int min_idx)
{
	struct arm_smccc_res res;
	unsigned int hw_idx;

	mutex_lock(&p30_cpu1_lock);
	if (!p30_cpu1_ready) {
		mutex_unlock(&p30_cpu1_lock);
		return -EAGAIN;
	}
	if (min_idx > p30_cpu1_max_idx) {
		mutex_unlock(&p30_cpu1_lock);
		return -ERANGE;
	}
	if (!min_idx && !p30_gpu_min_cpu1_idx) {
		mutex_unlock(&p30_cpu1_lock);
		return 0;
	}
	hw_idx = max(p30_cpu1_req_idx, min_idx);
	arm_smccc_smc(SPRD_SIP_SVC_DVFS_FREQ_SET, 1,
		      hw_idx, 0, 0, 0, 0, 0, &res);
	if (!res.a0)
		p30_gpu_min_cpu1_idx = min_idx;
	mutex_unlock(&p30_cpu1_lock);
	return res.a0 ? -EINVAL : 0;
}
EXPORT_SYMBOL_GPL(p30_cpu1_set_gpu_min_index);

struct sprd_cpufreq_data {
	struct device *cpu_dev;
	u32 cluster;
};

static int sprd_cpufreq_set_target(struct cpufreq_policy *policy,
				   unsigned int index)
{
	struct sprd_cpufreq_data *data = policy->driver_data;
	struct arm_smccc_res res;

	if (data->cluster == 1) {
		unsigned int hw_idx;

		mutex_lock(&p30_cpu1_lock);
		hw_idx = max(index, p30_gpu_min_cpu1_idx);
		if (hw_idx > p30_cpu1_max_idx) {
			mutex_unlock(&p30_cpu1_lock);
			return -ERANGE;
		}
		arm_smccc_smc(SPRD_SIP_SVC_DVFS_FREQ_SET, data->cluster,
			      hw_idx, 0, 0, 0, 0, 0, &res);
		if (!res.a0)
			p30_cpu1_req_idx = index;
		mutex_unlock(&p30_cpu1_lock);
	} else {
		arm_smccc_smc(SPRD_SIP_SVC_DVFS_FREQ_SET, data->cluster,
			      index, 0, 0, 0, 0, 0, &res);
	}

	if (res.a0) {
		dev_warn_ratelimited(data->cpu_dev, "DVFS FREQ_SET(%u,%u) -> %lx\n", data->cluster, index, res.a0);
		return -EINVAL;
	}

	return 0;
}

static unsigned int sprd_cpufreq_get_freq(unsigned int cpu)
{
	struct cpufreq_policy *policy = cpufreq_cpu_get_raw(cpu);
	struct sprd_cpufreq_data *data;
	struct arm_smccc_res res;

	if (!policy)
		return 0;

	data = policy->driver_data;

	arm_smccc_smc(SPRD_SIP_SVC_DVFS_FREQ_GET, data->cluster,
		      0, 0, 0, 0, 0, 0, &res);
	if (res.a0)
		return 0;

	do_div(res.a1, 1000);

	return (u32)res.a1;
}

static int sprd_cpufreq_table_init(struct cpufreq_policy *policy,
				   int temperature)
{
	struct sprd_cpufreq_data *data = policy->driver_data;
	struct arm_smccc_res res;
	unsigned int i, length, prev_khz = 0;
	int ret;

	arm_smccc_smc(SPRD_SIP_SVC_DVFS_TABLE_UPDATE, data->cluster,
		      temperature, 0, 0, 0, 0, 0, &res);
	if (res.a0) {
		dev_err(data->cpu_dev,
			"failed to get table for temperature %d\n",
			temperature);
		return -EINVAL;
	}

	length = res.a1;
	if (!length)
		return -EINVAL;

	for (i = 0; i < length; i++) {
		arm_smccc_smc(SPRD_SIP_SVC_DVFS_PAIR_GET, data->cluster,
			      i, 0, 0, 0, 0, 0, &res);
		if (res.a0) {
			dev_err(data->cpu_dev, "failed to get freq %d\n", i);
			return -EINVAL;
		}

		dev_dbg(data->cpu_dev, "[%d] freq: %lu voltage: %lu\n",
			i, res.a1, res.a2);

		if (res.a1 / 1000 <= prev_khz) {
			dev_err(data->cpu_dev, "invalid DVFS pair order at %u\n", i);
			return -EINVAL;
		}
		prev_khz = res.a1 / 1000;
		ret = dev_pm_opp_add(data->cpu_dev, res.a1, res.a2);
		if (ret) {
			dev_warn(data->cpu_dev, "failed to add freq %lu: %d\n",
				 res.a1, ret);
			return ret;
		}
	}

	arm_smccc_smc(SPRD_SIP_SVC_DVFS_FREQ_GET, data->cluster,
		      0, 0, 0, 0, 0, 0, &res);
	if (res.a0) {
		dev_err(data->cpu_dev, "failed to get initial frequency\n");
		return -EINVAL;
	}

	dev_dbg(data->cpu_dev, "initial frequency: %lu\n", res.a1);

	arm_smccc_smc(SPRD_SIP_SVC_DVFS_ENABLE, data->cluster,
		      0, 0, 0, 0, 0, 0, &res);
	if (res.a0) {
		dev_err(data->cpu_dev, "failed to enable DVFS\n");
		return -EINVAL;
	}

	ret = dev_pm_opp_init_cpufreq_table(data->cpu_dev, &policy->freq_table);
	if (!ret && data->cluster == 1 && length) {
		mutex_lock(&p30_cpu1_lock);
		p30_cpu1_max_idx = length - 1;
		p30_cpu1_ready = true;
		mutex_unlock(&p30_cpu1_lock);
	}
	if (ret) {
		dev_err(data->cpu_dev, "failed to init cpufreq table\n");
		return ret;
	}

	return 0;
}

static int sprd_cpufreq_init(struct cpufreq_policy *policy)
{
	struct device *cpufreq_dev = cpufreq_get_driver_data();
	struct sprd_cpufreq_data *data;
	struct of_phandle_args args;
	struct device *cpu_dev;
	struct device_node *np;
	int ret, temperature;
	u32 val;

	cpu_dev = get_cpu_device(policy->cpu);
	if (!cpu_dev)
		return -ENODEV;

	ret = of_perf_domain_get_sharing_cpumask(policy->cpu,
						 "performance-domains",
						 "#performance-domain-cells",
						 policy->cpus, &args);
	if (ret)
		return ret;
	of_node_put(args.np);

	data = kzalloc(sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	data->cpu_dev = cpu_dev;
	data->cluster = args.args[0];

	policy->driver_data = data;
	policy->dvfs_possible_from_any_cpu = true;

	for_each_available_child_of_node(cpufreq_dev->of_node, np) {
		ret = of_property_read_u32(np, "reg", &val);
		if (!ret && val == args.args[0])
			break;
	}

	if (!np) {
		dev_err(cpu_dev, "cluster %d not found\n", args.args[0]);
		kfree(data);
		return -ENODEV;
	}

	ret = of_property_read_u32(np, "sprd,transition-delay-us", &val);
	if (!ret)
		policy->transition_delay_us = val;

	ret = of_property_read_u32(np, "sprd,default-temperature", &val);
	if (!ret)
		temperature = val;
	else
		temperature = SPRD_CPUFREQ_MIN_TEMPERATURE;

	of_node_put(np);
	ret = sprd_cpufreq_table_init(policy, temperature);
	if (ret) {
		dev_pm_opp_remove_all_dynamic(cpu_dev);
		kfree(data);
		return ret;
	}

	dev_pm_opp_set_sharing_cpus(cpu_dev, policy->cpus);

	return 0;
}

static void sprd_cpufreq_exit(struct cpufreq_policy *policy)
{
	struct sprd_cpufreq_data *data = policy->driver_data;

	dev_pm_opp_free_cpufreq_table(data->cpu_dev, &policy->freq_table);
	dev_pm_opp_remove_all_dynamic(data->cpu_dev);
	kfree(data);
}

static struct cpufreq_driver sprd_cpufreq_driver = {
	.name = "sprd",
	.flags = CPUFREQ_HAVE_GOVERNOR_PER_POLICY |
		 CPUFREQ_NEED_INITIAL_FREQ_CHECK |
		 CPUFREQ_IS_COOLING_DEV,
	.verify = cpufreq_generic_frequency_table_verify,
	.target_index = sprd_cpufreq_set_target,
	.get = sprd_cpufreq_get_freq,
	.init = sprd_cpufreq_init,
	.exit = sprd_cpufreq_exit,
	.register_em = cpufreq_register_em_with_opp,
	.set_boost = cpufreq_boost_set_sw,
};

static int sprd_cpufreq_cluster_init(struct device *dev,
				     struct device_node *np,
				     bool first_cluster)
{
	struct arm_smccc_res res;
	struct nvmem_cell *cell;
	u32 cluster, val;
	u64 version;
	size_t len;
	u8 *buf;
	int ret;

	ret = of_property_read_u32(np, "reg", &cluster);
	if (ret)
		return 0;

	ret = of_property_read_u32(np, "sprd,voltage-step", &val);
	if (!ret) {
		arm_smccc_smc(SPRD_SIP_SVC_DVFS_STEP_SET, cluster,
			      val, 0, 0, 0, 0, 0, &res);
		if (res.a0) {
			dev_err(dev, "%pOF: failed to set step\n", np);
			return -EINVAL;
		}
	}

	ret = of_property_read_u32(np, "sprd,voltage-margin", &val);
	if (!ret) {
		arm_smccc_smc(SPRD_SIP_SVC_DVFS_MARGIN_SET, cluster,
			      val, 0, 0, 0, 0, 0, &res);
		if (res.a0) {
			dev_err(dev, "%pOF: failed to set margin\n", np);
			return -EINVAL;
		}
	}

	ret = of_property_read_u32(np, "sprd,pmic-type", &val);
	if (!ret) {
		arm_smccc_smc(SPRD_SIP_SVC_DVFS_PMIC_SET, cluster,
			      val, 0, 0, 0, 0, 0, &res);
		if (res.a0) {
			dev_err(dev, "%pOF: failed to set pmic type\n", np);
			return -EINVAL;
		}
	}

	/*
	 * This is not just for debugging, it is required as part of
	 * the fixed initialization sequence.
	 */
	if (first_cluster) {
		arm_smccc_smc(SPRD_SIP_SVC_DVFS_DEBUG_INIT,
			      0, 0, 0, 0, 0, 0, 0, &res);
		if (res.a0) {
			dev_err(dev, "failed to call DVFS_DEBUG_INIT\n");
			return -EINVAL;
		}
	}

	cell = of_nvmem_cell_get(np, "dvfs_bin");
	if (IS_ERR(cell))
		return dev_err_probe(dev, PTR_ERR(cell),
				     "%pOF: failed to get DVFS bin\n", np);

	buf = nvmem_cell_read(cell, &len);
	if (IS_ERR(buf)) {
		dev_err(dev, "%pOF: failed to read DVFS bin\n", np);
		nvmem_cell_put(cell);
		return PTR_ERR(buf);
	}

	dev_dbg(dev, "%pOF: DVFS bin is %d\n", np, *buf);

	arm_smccc_smc(SPRD_SIP_SVC_DVFS_BIN_SET, cluster,
		      *buf, 0, 0, 0, 0, 0, &res);
	kfree(buf);
	nvmem_cell_put(cell);
	if (res.a0) {
		dev_warn(dev, "%pOF: DVFS bin set returned %lx\n", np, res.a0);
	}

	ret = of_property_read_u64(dev->of_node, "sprd,soc-version", &version);
	if (!ret) {
		arm_smccc_smc(SPRD_SIP_SVC_DVFS_VERSION_SET, cluster,
			      version, 0, 0, 0, 0, 0, &res);
		if (res.a0) {
			dev_err(dev, "%pOF: failed to set SoC version\n", np);
			return -EINVAL;
		}
	}

	return 0;
}

static int sprd_cpufreq_probe(struct platform_device *pdev)
{
	struct arm_smccc_res res;
	struct device_node *np;
	bool first_cluster = true;
	int ret;

	if (!p30_enable)
		return -ENODEV;

	for_each_available_child_of_node(pdev->dev.of_node, np) {
		ret = sprd_cpufreq_cluster_init(&pdev->dev, np, first_cluster);
		if (ret)
			return ret;
		first_cluster = false;
	}

	arm_smccc_smc(SPRD_SIP_SVC_DVFS_INIT,
		      0, 0, 0, 0, 0, 0, 0, &res);
	if (res.a0) {
		dev_err(&pdev->dev, "failed to initialize DVFS\n");
		return -EINVAL;
	}

	sprd_cpufreq_driver.driver_data = &pdev->dev;

	return cpufreq_register_driver(&sprd_cpufreq_driver);
}

static const struct of_device_id sprd_cpufreq_of_match[] = {
	{ .compatible = "sprd,cpufreq-v2" },
	{ }
};
MODULE_DEVICE_TABLE(of, sprd_cpufreq_of_match);

static struct platform_driver sprd_cpufreq_platform_driver = {
	.probe = sprd_cpufreq_probe,
	.driver = {
		.name = "sprd-cpufreq-v2",
		.of_match_table = sprd_cpufreq_of_match,
	},
};
module_platform_driver(sprd_cpufreq_platform_driver);

MODULE_DESCRIPTION("Spreadtrum/Unisoc cpufreq v2 driver");
MODULE_LICENSE("GPL");
