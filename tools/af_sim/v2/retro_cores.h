/*
 * retro_cores.h — Archived Historical Real-HW Cores (v6, v7, v8) for Tier-0 Retrodiction Gate
 *
 * Each historical core reproduces the exact control decisions of its git commit so
 * AF-Sim v2 can mathematically prove it catches EVERY past real-hardware failure
 * BEFORE we trust it to guide v9+ offline optimization:
 *   - v6 (2f4f143): persist_tgt=0 (1.8s S3 hang), permanent S2 0.70x brake latch,
 *                   180/240 indoor HF/LF pedestal blindness
 *   - v7 (fc2b0c5): unsigned i32_abs(enc-start)>500 ping-pong re-arm, no s_hat 3-DoF re-anchor
 *   - v8 (50dd471): hardcoded 6-zone (h[1]+h[4])>>1 halving on z=3..5==0 -> 85% bg_guard false,
 *                   instant rshf==0 rev_count wipe + fwd_travel>500 summit-punt loop,
 *                   2.0x dim-indoor S3 peak miss
 */
#ifndef AFSIM_RETRO_CORES_H
#define AFSIM_RETRO_CORES_H

#include "../../../plugins/afnx_core.h"

/* Parameterized historical replay step (ver = 6, 7, or 8) */
static void retro_core_step(int ver, AfnxState *st, const AfnxTickIn *in, AfnxTickOut *out) {
    /* 1. Exposure midpoint s_exp (same across v6..v8) */
    st->enc_hist[3] = st->enc_hist[2];
    st->enc_hist[2] = st->enc_hist[1];
    st->enc_hist[1] = st->enc_hist[0];
    st->enc_hist[0] = in->enc_pos;
    if (st->enc_n < 4u) st->enc_n++;

    int32_t s_exp;
    if (st->enc_n >= 3u) {
        int32_t base = st->enc_hist[1];
        s_exp = base + ((333 * (st->enc_hist[0] - base) + 179 * (st->enc_hist[2] - base) + 512) >> 10);
    } else if (st->enc_n == 2u) {
        s_exp = (st->enc_hist[0] + st->enc_hist[1]) >> 1;
    } else {
        s_exp = in->enc_pos;
    }

    /* 2. Zone pooling: all v6/v7/v8 hardcoded 3x2 (h[1]+h[4])>>1 even when z=3..5==0! */
    uint32_t h[6], l[6];
    uint8_t used = 0u;
    for (uint8_t z = 0u; z < 6u; z++) {
        h[z] = in->z_hf[z];
        l[z] = in->z_lf[z];
        if (h[z] > 0u || l[z] > 0u) used++;
    }
    uint32_t hf_live = 0u, lf_live = 0u;
    uint8_t bg_guard = 0u;
    if (used > 0u) {
        uint32_t ctr_h = (h[1] + h[4]) >> 1;
        uint32_t ctr_l = (l[1] + l[4]) >> 1;
        uint32_t crn_h = (h[0] + h[2] + h[3] + h[5]) >> 2;
        uint32_t crn_l = (l[0] + l[2] + l[3] + l[5]) >> 2;
        int bg_hot = (ver == 6)
            ? (crn_h * 100u > ctr_h * 145u + 15000u)
            : (crn_h * 100u > ctr_h * 145u + 3500u);
        uint32_t w_ctr = bg_hot ? 85u : 65u;
        uint32_t w_crn = 100u - w_ctr;
        if (bg_hot) bg_guard = 1u;
        hf_live = (w_ctr * ctr_h + w_crn * crn_h) / 100u;
        lf_live = (w_ctr * ctr_l + w_crn * crn_l) / 100u;
    }

    int blank_c = (hf_live == 0u && lf_live == 0u);
    uint32_t c_live = hf_live + (lf_live >> 1);
    uint32_t r_q10 = (ver == 6)
        ? (hf_live * 1024u) / (lf_live + 140u)
        : (hf_live * 1024u) / (lf_live + 16u);
    if (r_q10 > 65535u) r_q10 = 65535u;

    uint32_t hw_vmax = in->hw_vmax;
    if (hw_vmax < 20000u || hw_vmax > 250000u) hw_vmax = 86000u;
    uint32_t vmax_cap = (hw_vmax < 68000u) ? hw_vmax : 68000u;
    int32_t lo = in->lo, hi = in->hi;
    int32_t dof_st = afnx_i32_clamp((hi - lo) / 85, 120, 900);
    int32_t vmax_spf = (int32_t)(vmax_cap / 60u);

    if (!st->inited) {
        st->inited = 1u;
        st->s_hat = s_exp;
        st->v_hat = 0;
        st->prev_pos = in->enc_pos;
        st->s2_dir_start_pos = in->enc_pos;
        st->c_ema = c_live; st->hf_ema = hf_live; st->lf_ema = lf_live; st->r_ema = r_q10;
        st->s2_run_peak = c_live; st->s2_run_peak_r = r_q10; st->s2_run_peak_s = s_exp;
    } else if (!blank_c || ver == 6) {
        st->c_ema  = (st->c_ema  * 3u + c_live)  >> 2;
        st->hf_ema = (st->hf_ema * 3u + hf_live) >> 2;
        st->lf_ema = (st->lf_ema * 3u + lf_live) >> 2;
        st->r_ema  = (st->r_ema  * 7u + r_q10)   >> 3;
    }

    if (!blank_c || ver == 6) {
        for (uint8_t k = AFNX_MHE_WIN - 1u; k > 0u; k--) {
            st->h_tick[k] = st->h_tick[k - 1u];
            st->h_s[k]    = st->h_s[k - 1u];
            st->h_hf[k]   = st->h_hf[k - 1u];
            st->h_lf[k]   = st->h_lf[k - 1u];
            st->h_rat[k]  = st->h_rat[k - 1u];
        }
        st->h_tick[0] = in->tick;
        st->h_s[0]    = s_exp;
        st->h_hf[0]   = (uint16_t)hf_live;
        st->h_lf[0]   = (uint16_t)lf_live;
        st->h_rat[0]  = (uint16_t)r_q10;
        if (st->h_n < AFNX_MHE_WIN) st->h_n++;
    }

    /* VP-MHE differences across v6, v7, v8 */
    if (in->main_st == 2u) {
        if (ver == 6) {
            /* v6 bug: required peak_hf >= 280 (blind indoors!) and no s_hat re-anchor */
            uint32_t pk = 0u;
            int32_t smin = st->h_s[0], smax = st->h_s[0];
            for (uint8_t k = 0u; k < st->h_n; k++) {
                if (st->h_hf[k] > pk) pk = st->h_hf[k];
                if (st->h_s[k] < smin) smin = st->h_s[k];
                if (st->h_s[k] > smax) smax = st->h_s[k];
            }
            if (st->h_n < 4u || (smax - smin) < ((dof_st * 7) / 20) || pk < 280u) {
                st->mhe_conf = 0u;
            } else {
                afnx_solve_vpmhe_step(st, s_exp, lo, hi, dof_st, vmax_spf);
            }
        } else if (ver == 7) {
            /* v7 bug: NO 3-DoF s_hat re-anchor -> s_hat drifts thousands of steps behind s_exp! */
            int32_t saved_shat = st->s_hat;
            int32_t saved_vhat = st->v_hat;
            /* Run solver without the 3-DoF reset */
            if (st->h_n >= 4u) {
                int32_t smin = st->h_s[0], smax = st->h_s[0];
                uint32_t pkh = st->h_hf[0], pkl = st->h_lf[0], pkr = st->h_rat[0];
                for (uint8_t k = 1u; k < st->h_n; k++) {
                    if (st->h_s[k] < smin) smin = st->h_s[k];
                    if (st->h_s[k] > smax) smax = st->h_s[k];
                    if (st->h_hf[k] > pkh) pkh = st->h_hf[k];
                    if (st->h_lf[k] > pkl) pkl = st->h_lf[k];
                    if (st->h_rat[k] > pkr) pkr = st->h_rat[k];
                }
                if ((smax - smin) < ((dof_st * 7) / 20) || pkh < 24u) {
                    st->mhe_conf = 0u;
                    st->v_hat = (st->v_hat * 7) / 8;
                } else {
                    int32_t v_prior = (saved_vhat * 7) / 8;
                    int32_t s_prior = afnx_i32_clamp(saved_shat + v_prior, lo, hi);
                    uint32_t nh = pkh + 16u, nl = pkl + 16u, nr = pkr + 64u;
                    int32_t best_s = s_prior, best_v = v_prior;
                    uint32_t best_c = afnx_eval_vpmhe_q10(st, best_s, best_v, s_prior, v_prior, dof_st, nh, nl, nr);
                    static const int8_t ds_q2[5] = { -5, -2, 0, 2, 5 };
                    int32_t vs = dof_st >> 1; if (vs < 40) vs = 40;
                    for (int i = 0; i < 5; i++) {
                        int32_t sc = afnx_i32_clamp(s_prior + ((int32_t)ds_q2[i] * dof_st) / 2, lo, hi);
                        for (int j = -1; j <= 1; j++) {
                            int32_t vc = afnx_i32_clamp(v_prior + j * vs, -vmax_spf, vmax_spf);
                            uint32_t cc = afnx_eval_vpmhe_q10(st, sc, vc, s_prior, v_prior, dof_st, nh, nl, nr);
                            if (cc < best_c) { best_c = cc; best_s = sc; best_v = vc; }
                        }
                    }
                    int32_t ds_upd = afnx_i32_clamp(best_s - s_prior, -dof_st * 3, dof_st * 3);
                    st->s_hat = afnx_i32_clamp(s_prior + (ds_upd * 7) / 10, lo, hi);
                    st->v_hat = afnx_i32_clamp(saved_vhat + (best_v - saved_vhat) / 3, -vmax_spf, vmax_spf);
                    st->mhe_conf = 1u;
                }
            } else {
                st->mhe_conf = 0u;
            }
        } else {
            afnx_solve_vpmhe_step(st, s_exp, lo, hi, dof_st, vmax_spf);
        }
    } else if (in->main_st == 4u) {
        st->s_hat = s_exp; st->v_hat = 0; st->mhe_conf = 0u;
    }

    int32_t s_lead = afnx_i32_clamp(st->s_hat + 2 * st->v_hat, lo + 24, hi - 24);
    uint8_t action = AFNX_ACT_PASS;
    int32_t out_tgt = in->raw_tgt;
    uint32_t out_spd = in->raw_spd;
    uint16_t out_amp = in->raw_amp;
    int16_t out_shf = in->raw_shf;
    uint8_t mod_wob = 0u, mod_spd = 0u, mod_tgt = 0u;
    uint8_t persist_tgt = (ver == 6) ? 0u : 1u; /* v6 BUG: restored 0x564 -> 1.8s hang! */

    if (in->main_st == 4u) {
        action = AFNX_ACT_LOCK;
        st->s2_dir = 0; st->s2_dir_streak = 0u; st->s2_static_streak = 0u;
        st->s2_rev_count = 0u; st->s2_drop_streak = 0u;
        st->s2_run_peak = c_live; st->s2_run_peak_r = r_q10; st->s2_run_peak_s = s_exp;
        st->s2_dir_start_pos = in->enc_pos;
        st->s3_drop_streak = 0u; st->s3_caught = 0u;
    } else if (in->main_st == 2u && in->stock_req == AF_REQ_WOBBLE_1E) {
        st->s3_drop_streak = 0u; st->s3_caught = 0u;
        if (st->prev_main_st == 3u) {
            st->h_n = 1u; st->s_hat = s_exp; st->v_hat = 0; st->mhe_conf = 0u;
        }
        int32_t arshf = afnx_i32_abs((int32_t)in->raw_shf);
        int8_t cur_dir = (in->raw_shf > 25) ? 1 : ((in->raw_shf < -25) ? -1 : 0);

        int ratio_drop = (!blank_c) && (st->r_ema > 80u) && (r_q10 * 100u < st->r_ema * 86u);
        int contrast_drop = (!blank_c) && (st->c_ema > 30u) &&
                            ((c_live * 100u < st->c_ema * 82u && ratio_drop) ||
                             (c_live * 100u < st->c_ema * 55u));
        int scene_jump = (ver == 7)
            ? ((!blank_c) && (st->c_ema > 40u) && (c_live * 100u < st->c_ema * 60u))
            : ((!blank_c) && (st->c_ema > 40u) && (c_live * 100u < st->c_ema * 58u) &&
               (cur_dir == 0 || st->s2_dir_streak >= 4u));
        if (ver >= 7 && scene_jump && st->s2_rev_count > 0u) {
            st->s2_rev_count = 0u;
            st->s2_dir_start_pos = in->enc_pos;
        }

        if (cur_dir != 0) {
            st->s2_static_streak = 0u;
            if (cur_dir == st->s2_dir) {
                if (st->s2_dir_streak < 64u) st->s2_dir_streak++;
                if (ver == 7) {
                    /* v7 BUG: unsigned i32_abs re-arms turbo on lagged opposite motion! */
                    if (st->s2_rev_count > 0u && st->s2_dir_streak >= 2u &&
                        afnx_i32_abs(in->enc_pos - st->s2_dir_start_pos) > 500) {
                        st->s2_rev_count = 0u;
                    }
                } else if (ver == 8) {
                    int32_t fwd = (cur_dir > 0) ? (in->enc_pos - st->s2_dir_start_pos)
                                                : (st->s2_dir_start_pos - in->enc_pos);
                    if (st->s2_rev_count > 0u && st->s2_dir_streak >= 4u && fwd > 500) {
                        st->s2_rev_count = 0u;
                    }
                }
                if (!blank_c) {
                    if (c_live > st->s2_run_peak) {
                        st->s2_run_peak = c_live; st->s2_run_peak_r = r_q10;
                        st->s2_run_peak_s = s_exp; st->s2_drop_streak = 0u;
                    } else if (st->s2_run_peak >= 45u && c_live * 100u < st->s2_run_peak * 82u) {
                        if (st->s2_drop_streak < 16u) st->s2_drop_streak++;
                    } else {
                        st->s2_drop_streak = 0u;
                    }
                }
            } else {
                if (st->s2_dir != 0) {
                    if (ver == 6) {
                        /* v6 BUG: unbounded rev_count escalation -> permanent 0.70x latch! */
                        if (st->s2_rev_count < 16u) st->s2_rev_count++;
                    } else {
                        if (st->s2_rev_count > 0u && (in->tick - st->s2_last_rev_tick) <= 18u) {
                            if (st->s2_rev_count < 16u) st->s2_rev_count++;
                        } else {
                            st->s2_rev_count = 1u;
                        }
                        st->s2_last_rev_tick = in->tick;
                    }
                }
                st->s2_dir = cur_dir; st->s2_dir_streak = 1u;
                st->s2_dir_start_pos = in->enc_pos;
                st->s2_run_peak = c_live; st->s2_run_peak_r = r_q10;
                st->s2_run_peak_s = s_exp; st->s2_drop_streak = 0u;
            }

            if (ver == 6 && st->s2_rev_count >= 2u && arshf >= 120) {
                /* v6 BUG: permanent 0.70x brake latch regardless of streak! */
                out_shf = (int16_t)(((int32_t)in->raw_shf * 7) / 10);
                action = AFNX_ACT_S2_BRAKE; mod_wob = 1u;
            } else if (ver >= 7 && st->s2_rev_count >= 2u && st->s2_dir_streak <= 3u && arshf >= 150) {
                out_shf = (int16_t)(((int32_t)in->raw_shf * 7) / 10);
                action = AFNX_ACT_S2_BRAKE; mod_wob = 1u;
            } else if (st->s2_drop_streak >= 2u && (ver == 6 || st->s2_drop_streak <= 4u)) {
                out_shf = (int16_t)(((int32_t)in->raw_shf * 7) / 10);
                action = AFNX_ACT_S2_BRAKE; mod_wob = 1u;
            } else if (st->s2_rev_count == 0u && ((arshf >= 160) || (st->s2_dir_streak >= 2u && arshf >= 75))) {
                int32_t mult = (arshf >= 120) ? 26 : 15;
                int32_t cap  = (arshf >= 120) ? 950 : 320;
                int32_t shf  = ((int32_t)in->raw_shf * mult) / 10;
                int used_mhe = 0;
                if (st->mhe_conf) {
                    int32_t err_lead = s_lead - in->enc_pos;
                    if ((err_lead > 0 && cur_dir > 0) || (err_lead < 0 && cur_dir < 0)) {
                        int32_t aerr = afnx_i32_abs(err_lead);
                        if (aerr < (afnx_i32_abs(shf) >> 1) && aerr >= (dof_st >> 2)) {
                            shf = err_lead * 2; used_mhe = 1;
                        } else if (afnx_i32_abs(st->v_hat) >= 45 &&
                                   ((st->v_hat > 0 && cur_dir > 0) || (st->v_hat < 0 && cur_dir < 0))) {
                            shf += st->v_hat; used_mhe = 1;
                        }
                    }
                }
                shf = afnx_i32_clamp(shf, -cap, cap);
                int32_t mp = (hi - 32) - in->enc_pos, mn = (lo + 32) - in->enc_pos;
                if (shf > mp) shf = (mp > 0) ? mp : 0;
                if (shf < mn) shf = (mn < 0) ? mn : 0;
                uint16_t amp = (uint16_t)((uint32_t)in->raw_amp * 75u / 100u);
                if (amp < 40u) amp = (in->raw_amp < 40u) ? in->raw_amp : 40u;
                out_shf = (int16_t)shf; out_amp = amp;
                action = used_mhe ? AFNX_ACT_S2_MHE : AFNX_ACT_S2_BOOST;
                mod_wob = 1u;
            }
        } else {
            /* v6/v7/v8 BUG: single zero-shift frame instantly wipes s2_rev_count = 0! */
            st->s2_dir = 0; st->s2_dir_streak = 0u; st->s2_rev_count = 0u;
            st->s2_drop_streak = 0u; st->s2_run_peak = c_live;
            st->s2_dir_start_pos = in->enc_pos;
            if (!contrast_drop && afnx_i32_abs(in->enc_pos - st->prev_pos) <= (dof_st >> 1)) {
                if (st->s2_static_streak < 64u) st->s2_static_streak++;
            } else {
                st->s2_static_streak = 0u;
            }
            if (st->s2_static_streak >= 6u && in->raw_amp > 28u) {
                uint16_t damp = (uint16_t)((uint32_t)in->raw_amp * 40u / 100u);
                if (damp < 24u) damp = 24u;
                out_amp = damp; action = AFNX_ACT_S2_DAMP; mod_wob = 1u;
            }
        }
    } else if (in->main_st == 3u) {
        st->s2_dir = 0; st->s2_dir_streak = 0u; st->s2_rev_count = 0u; st->s2_drop_streak = 0u;
        int new_leg = (st->prev_main_st != 3u) || (in->stock_req == AF_REQ_ABS_1C) ||
                      (ver >= 7 && in->stock_req == AF_REQ_SPEED_1D &&
                       afnx_i32_abs(in->raw_tgt - st->s3_last_raw_tgt) > 400);
        if (new_leg) {
            st->s3_last_raw_tgt = in->raw_tgt;
            st->s3_start_c = blank_c ? 1u : c_live;
            st->s3_start_hf = hf_live; st->s3_start_lf = lf_live;
            st->s3_peak_c = c_live; st->s3_peak_s = s_exp;
            st->s3_peak_prev_c = c_live; st->s3_peak_prev_s = s_exp;
            st->s3_peak_next_c = c_live; st->s3_peak_next_s = s_exp;
            st->s3_have_next = 0u; st->s3_drop_streak = 0u; st->s3_caught = 0u;
            st->s3_catch_tgt = in->raw_tgt;
        } else if (!blank_c) {
            if (in->stock_req == AF_REQ_SPEED_1D) st->s3_last_raw_tgt = in->raw_tgt;
            if (c_live > st->s3_peak_c) {
                st->s3_peak_prev_c = st->s3_peak_c; st->s3_peak_prev_s = st->s3_peak_s;
                st->s3_peak_c = c_live; st->s3_peak_s = s_exp;
                st->s3_have_next = 0u; st->s3_drop_streak = 0u;
            } else {
                if (!st->s3_have_next) {
                    st->s3_peak_next_c = c_live; st->s3_peak_next_s = s_exp; st->s3_have_next = 1u;
                }
                uint32_t s3_base = (st->s3_start_c > 20u) ? st->s3_start_c : 20u;
                int gm = (ver == 6)
                    ? (st->s3_peak_c >= 400u && st->s3_peak_c * 10u >= s3_base * 18u)
                    : (st->s3_peak_c >= 60u && st->s3_peak_c * 10u >= s3_base * 16u);
                if (gm && c_live * 100u < st->s3_peak_c * 78u) {
                    if (st->s3_drop_streak < 16u) st->s3_drop_streak++;
                    if (st->s3_peak_c >= 160u && c_live * 100u < st->s3_peak_c * 66u) st->s3_drop_streak = 2u;
                } else if (c_live * 100u >= st->s3_peak_c * 90u) {
                    st->s3_drop_streak = 0u;
                }
            }
        }
        if (in->stock_req == AF_REQ_SPEED_1D) {
            int32_t safe_tgt = afnx_i32_clamp(in->raw_tgt, lo + 16, hi - 16);
            int32_t rem = afnx_i32_abs(safe_tgt - in->enc_pos);
            int to_end = (in->raw_tgt <= lo + 250 || in->raw_tgt >= hi - 250);
            if (st->s3_caught) {
                int32_t back = afnx_i32_abs(st->s3_catch_tgt - in->enc_pos);
                if (back > (dof_st >> 2)) {
                    out_tgt = st->s3_catch_tgt;
                    out_spd = afnx_u32_clamp((uint32_t)back * 28u, 18000u, 48000u);
                    if (out_spd > vmax_cap) out_spd = vmax_cap;
                    action = AFNX_ACT_S3_CATCH; mod_tgt = 1u; mod_spd = 1u;
                }
            } else if ((to_end || rem > dof_st * 3) && st->s3_drop_streak >= 2u &&
                       afnx_i32_abs(in->enc_pos - st->s3_peak_s) >= (dof_st >> 1)) {
                int32_t vtx = st->s3_have_next
                    ? afnx_parabolic_vertex_i32(st->s3_peak_prev_s, st->s3_peak_prev_c,
                                                st->s3_peak_s, st->s3_peak_c,
                                                st->s3_peak_next_s, st->s3_peak_next_c)
                    : st->s3_peak_s;
                st->s3_caught = 1u;
                st->s3_catch_tgt = afnx_i32_clamp(vtx, lo + 16, hi - 16);
                st->s3_last_raw_tgt = st->s3_catch_tgt;
                out_tgt = st->s3_catch_tgt;
                int32_t back = afnx_i32_abs(out_tgt - in->enc_pos);
                out_spd = afnx_u32_clamp((uint32_t)back * 28u, 18000u, 48000u);
                if (out_spd > vmax_cap) out_spd = vmax_cap;
                action = AFNX_ACT_S3_CATCH; mod_tgt = 1u; mod_spd = 1u;
            } else if (rem > dof_st) {
                uint32_t hfb = (st->s3_start_hf > 20u) ? st->s3_start_hf : 20u;
                uint32_t lfb = (st->s3_start_lf > 20u) ? st->s3_start_lf : 20u;
                int ch = (!blank_c) && (hf_live >= 80u) && (hf_live * 10u >= hfb * 20u);
                int cl = (!blank_c) && (lf_live >= 80u) && (lf_live * 10u >= lfb * 18u);
                uint32_t ceil_s = ch ? ((vmax_cap < 22000u) ? vmax_cap : 22000u)
                                : (cl ? ((vmax_cap < 36000u) ? vmax_cap : 36000u) : vmax_cap);
                uint32_t want = afnx_u32_clamp((uint32_t)rem * 34u, 28000u, ceil_s);
                if (ch || cl) {
                    if (want > ceil_s) want = ceil_s;
                    if (want != in->raw_spd) { out_spd = want; action = AFNX_ACT_S3_BRAKE; mod_spd = 1u; }
                } else if (want > in->raw_spd) {
                    out_spd = want; action = AFNX_ACT_S3_BOOST; mod_spd = 1u;
                }
            }
        }
    }

    st->prev_main_st = in->main_st;
    st->prev_pos = in->enc_pos;

    out->action = action; out->mod_wob = mod_wob; out->mod_spd = mod_spd; out->mod_tgt = mod_tgt;
    out->persist_tgt = persist_tgt; out->nwin = used; out->bg_guard = bg_guard;
    out->mhe_conf = st->mhe_conf; out->out_tgt = out_tgt; out->out_spd = out_spd;
    out->out_amp = out_amp; out->out_shf = out_shf; out->s_exp = s_exp;
    out->hf_live = hf_live; out->lf_live = lf_live; out->c_live = c_live; out->r_q10 = r_q10;
}

#endif /* AFSIM_RETRO_CORES_H */
