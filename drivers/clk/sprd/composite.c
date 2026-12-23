// SPDX-License-Identifier: GPL-2.0
//
// Spreadtrum composite clock driver
//
// Copyright (C) 2017 Spreadtrum, Inc.
// Author: Chunyan Zhang <chunyan.zhang@spreadtrum.com>

#include <linux/clk-provider.h>

#include "composite.h"

static int sprd_comp_determine_rate(struct clk_hw *hw,
				    struct clk_rate_request *req)
{
	struct sprd_comp *cc = hw_to_sprd_comp(hw);

	return divider_determine_rate(hw, req, NULL, cc->div.width, 0);
}

static unsigned long sprd_comp_recalc_rate(struct clk_hw *hw,
					  unsigned long parent_rate)
{
	struct sprd_comp *cc = hw_to_sprd_comp(hw);

	return sprd_div_helper_recalc_rate(&cc->common, &cc->div, parent_rate);
}

static int sprd_comp_set_rate(struct clk_hw *hw, unsigned long rate,
			     unsigned long parent_rate)
{
	struct sprd_comp *cc = hw_to_sprd_comp(hw);

	return sprd_div_helper_set_rate(&cc->common, &cc->div,
				       rate, parent_rate);
}

static u8 sprd_comp_get_parent(struct clk_hw *hw)
{
	struct sprd_comp *cc = hw_to_sprd_comp(hw);

	return sprd_mux_helper_get_parent(&cc->common, &cc->mux);
}

static int sprd_comp_set_parent(struct clk_hw *hw, u8 index)
{
	struct sprd_comp *cc = hw_to_sprd_comp(hw);

	return sprd_mux_helper_set_parent(&cc->common, &cc->mux, index);
}

const struct clk_ops sprd_comp_ops = {
	.get_parent	= sprd_comp_get_parent,
	.set_parent	= sprd_comp_set_parent,

	.determine_rate	= sprd_comp_determine_rate,
	.recalc_rate	= sprd_comp_recalc_rate,
	.set_rate	= sprd_comp_set_rate,
};
EXPORT_SYMBOL_GPL(sprd_comp_ops);

static int sprd_comp_parent_determine_rate(struct clk_hw *hw,
					   struct clk_rate_request *req)
{
	struct sprd_comp *cc = hw_to_sprd_comp(hw);
	struct clk_hw *parent;
	unsigned long rate_diff, best_rate_diff = ~0UL, best_rate = 0;
	int i, ret;

	req->best_parent_hw = NULL;
	for (i = 0; i < clk_hw_get_num_parents(hw); i++) {
		struct clk_rate_request tmp_req;

		parent = clk_hw_get_parent_by_index(hw, i);
		if (!parent)
			continue;
		clk_hw_forward_rate_request(hw, req, parent, &tmp_req, req->rate);
		tmp_req.best_parent_hw = parent;
		tmp_req.best_parent_rate = clk_hw_get_rate(parent);
		ret = divider_determine_rate(hw, &tmp_req, NULL, cc->div.width, 0);
		if (ret)
			continue;
		rate_diff = req->rate >= tmp_req.rate ? req->rate - tmp_req.rate :
						       tmp_req.rate - req->rate;
		if (!rate_diff || !req->best_parent_hw || best_rate_diff > rate_diff) {
			req->best_parent_hw = parent;
			req->best_parent_rate = tmp_req.best_parent_rate;
			best_rate_diff = rate_diff;
			best_rate = tmp_req.rate;
		}
		if (!rate_diff)
			return 0;
	}
	req->rate = best_rate;
	return 0;
}

const struct clk_ops sprd_comp_parent_ops = {
	.get_parent = sprd_comp_get_parent,
	.set_parent = sprd_comp_set_parent,
	.determine_rate = sprd_comp_parent_determine_rate,
	.recalc_rate = sprd_comp_recalc_rate,
	.set_rate = sprd_comp_set_rate,
};
EXPORT_SYMBOL_GPL(sprd_comp_parent_ops);
