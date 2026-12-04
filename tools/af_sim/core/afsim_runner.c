/*
 * afsim_runner.c — 4-Thread Parallel Batch Simulator with Compute-Latency Feedback & Blind OOD
 */
#define _POSIX_C_SOURCE 200809L
#include "afsim_types.h"
#include <dlfcn.h>
#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

static int cmp_float(const void *a, const void *b) {
    float fa = *(const float *)a;
    float fb = *(const float *)b;
    return (fa > fb) - (fa < fb);
}

#ifdef AFSIM_BUILD_CLI
static double now_sec(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}
#endif

void afsim_run_episode(S5Controller *ctrl,
                       const S5LensProfile *lens,
                       const S5ScenarioSpec *sc,
                       S5OpticsMode opt_mode,
                       int hw_strict,
                       const char *suite_tag,
                       uint32_t seed_offset,
                       S5EpisodeMetrics *out_m,
                       S5FrameTraceRow *out_trace,
                       uint8_t *out_sample_y) {
    memset(out_m, 0, sizeof(*out_m));
    snprintf(out_m->controller_id, sizeof(out_m->controller_id), "%s", ctrl->id);
    snprintf(out_m->lens_id, sizeof(out_m->lens_id), "%s", lens->id);
    snprintf(out_m->scenario_id, sizeof(out_m->scenario_id), "%s", sc->id);
    snprintf(out_m->track, sizeof(out_m->track), "%s", sc->track);
    snprintf(out_m->suite, sizeof(out_m->suite), "%s", suite_tag ? suite_tag : "dev");
    out_m->num_frames = sc->num_frames;

    uint32_t ep_seed = sc->seed ^ (seed_offset * 2654435761u) ^ (uint32_t)(lens->far_lim * 31);
    S5MotorPlant motor;
    S5SensorPlant sensor;
    S5PublicCameraInfo pub_cam;
    afsim_make_public_cam_info(lens, sc, &pub_cam);
    afsim_motor_init(&motor, lens, sc->init_focus_z_m, ep_seed ^ 0x1111u);
    afsim_sensor_init(&sensor, opt_mode, ep_seed ^ 0x2222u);
    sensor.hw_strict = hw_strict;

    /* Hard ABI isolation: non-privileged controllers NEVER receive priv_lens! */
    ctrl->reset(ctrl, &pub_cam, ctrl->privileged ? lens : NULL, ep_seed ^ 0x3333u);

    /* Compute-latency physical feedback penalty (anti-infinite-compute cheat!) */
    float cpu_ms = ctrl->est_cpu_ms ? ctrl->est_cpu_ms(ctrl) : 0.0f;
    float frame_ms = 1000.0f / (sc->fps > 1.0f ? sc->fps : 60.0f);
    uint32_t cadence_stride = 1u;
    if (!ctrl->privileged && cpu_ms > frame_ms) {
        cadence_stride = (uint32_t)ceilf(cpu_ms / frame_ms);
        if (cadence_stride < 2u) cadence_stride = 2u;
    }
    float extra_delay_ms = ctrl->privileged ? 0.0f : cpu_ms;

    float abs_err[AFSIM_MAX_FRAMES];
    float static_hunt[AFSIM_MAX_FRAMES];
    uint32_t n_frames = sc->num_frames > AFSIM_MAX_FRAMES ? AFSIM_MAX_FRAMES : sc->num_frames;
    float dt_s = 1.0f / sc->fps;

    uint32_t hit_1 = 0, hit_05 = 0;
    double sq_err_all = 0.0;
    double sq_err_mot = 0.0;
    uint32_t n_mot = 0;
    uint32_t n_static = 0;
    double static_dof_travel = 0.0;
    double static_step_travel = 0.0;
    uint32_t occ_frames = 0, occ_false = 0;

    int in_step = 0;
    uint32_t step_start_f = 0;
    float step_init_err = 0.0f;
    float step_init_lens_d = 0.0f;
    float step_react_sum = 0.0f, step_settle_sum = 0.0f;
    int step_cnt = 0, step_reacted = 0, step_settled = 0;
    int step_wrong_cnt = 0, step_checked_dir = 0;
    int step_crossed = 0;
    float max_overshoot = 0.0f;
    int settle_streak = 0;

    float prev_lens_d = afsim_step_to_diopter(lens, (float)motor.pos);
    int32_t prev_step = (int32_t)llround(motor.pos);
    S5LensCmd last_cmd;
    memset(&last_cmd, 0, sizeof(last_cmd));

    for (uint32_t f = 0; f < n_frames; f++) {
        float t_s = (float)f * dt_s;
        S5WorldFrame wf;
        sc->gen_frame(f, t_s, lens, sc->user_data, &wf);

        wf.true_diopter = 1.0f / (wf.subject_z_m > 0.10f ? wf.subject_z_m : 0.10f);
        wf.true_target_pos = afsim_diopter_to_step(lens, wf.true_diopter);
        wf.lens_diopter = afsim_step_to_diopter(lens, (float)motor.pos);
        /* 1.5-frame real DC-S5 sensor exposure + rolling-readout lag (pos_hist[0..1]) */
        double exp_pos_d = hw_strict ? (0.65 * motor.pos_hist[0] + 0.35 * motor.pos_hist[1]) : motor.pos;
        wf.obs_lens_diopter = afsim_step_to_diopter(lens, (float)exp_pos_d);
        wf.coc_mm = afsim_signed_coc_mm(lens, wf.true_diopter, wf.lens_diopter);
        wf.err_dof = wf.coc_mm / AFSIM_COC_1DOF_MM;

        S5AfObs obs;
        afsim_sensor_observe(&sensor, lens, &motor, &wf, f, sc->fps, sc->op_mode, &obs);

        S5LensCmd cmd;
        if (cadence_stride > 1u && (f % cadence_stride) != 0u) {
            /* Dropped compute frame due to >16.67ms Cortex-A7 budget overrun */
            cmd = last_cmd;
            out_m->dropped_frames++;
        } else {
            memset(&cmd, 0, sizeof(cmd));
            ctrl->step(ctrl, &obs, ctrl->privileged ? &wf : NULL, &cmd);
            last_cmd = cmd;
            /* Enqueue with real bus_latency + Cortex-A7 compute latency */
            afsim_motor_enqueue_delayed(&motor, lens, &cmd, extra_delay_ms);
        }

        if (cmd.cmd_id == AF_CMD_SPEED_1D) out_m->cmd_1d_cnt++;
        else if (cmd.cmd_id == AF_CMD_WOBBLE_1E) out_m->cmd_1e_cnt++;
        else if (cmd.cmd_id == AF_CMD_ABS_1C) out_m->cmd_1c_cnt++;

        afsim_motor_step_frame(&motor, lens, dt_s);

        float ae = fabsf(wf.err_dof);
        abs_err[f] = ae;
        if (ae <= 1.0f) hit_1++;
        if (ae <= 0.5f) hit_05++;
        sq_err_all += (double)ae * (double)ae;
        if (wf.is_motion_eval) {
            sq_err_mot += (double)ae * (double)ae;
            n_mot++;
        }

        float cur_lens_d = wf.lens_diopter;
        int32_t cur_step = (int32_t)llround(motor.pos);
        if (wf.is_static_eval && f > 0) {
            float frame_dof_mv = fabsf(afsim_signed_err_dof(lens, cur_lens_d, prev_lens_d));
            static_hunt[n_static++] = frame_dof_mv;
            static_dof_travel += frame_dof_mv;
            static_step_travel += fabs((double)(cur_step - prev_step));
        }

        if (wf.occ_active) {
            occ_frames++;
            float e_occ = fabsf(afsim_signed_err_dof(lens, 1.0f / (wf.occ_z_m > 0.15f ? wf.occ_z_m : 0.15f), cur_lens_d));
            if (ae > 1.5f && e_occ < ae * 0.7f) occ_false++;
        }

        if (wf.is_step_event && fabsf(wf.err_dof) > 1.5f) {
            if (in_step && !step_settled) {
                step_settle_sum += (float)(f - step_start_f) * dt_s * 1000.0f;
            }
            in_step = 1;
            step_start_f = f;
            step_init_err = wf.err_dof;
            step_init_lens_d = wf.lens_diopter;
            step_reacted = 0;
            step_settled = 0;
            step_checked_dir = 0;
            step_crossed = 0;
            settle_streak = 0;
            step_cnt++;
        }
        if (in_step && f > step_start_f) {
            float lens_mv_dof = afsim_signed_err_dof(lens, wf.lens_diopter, step_init_lens_d);
            float lens_progress = (step_init_err > 0.0f) ? lens_mv_dof : -lens_mv_dof;
            if (!step_checked_dir && fabsf(lens_mv_dof) >= 0.45f) {
                step_checked_dir = 1;
                if (lens_progress < 0.0f) step_wrong_cnt++;
            }
            if (!step_reacted && lens_progress >= 0.45f) {
                step_reacted = 1;
                step_react_sum += (float)(f - step_start_f) * dt_s * 1000.0f;
            }
            if ((step_init_err > 0.0f && wf.err_dof < 0.0f) ||
                (step_init_err < 0.0f && wf.err_dof > 0.0f)) {
                step_crossed = 1;
                if (ae > max_overshoot) max_overshoot = ae;
            }
            if (!step_settled) {
                if (ae <= 1.0f) {
                    settle_streak++;
                    if (settle_streak >= 4) {
                        step_settled = 1;
                        step_settle_sum += (float)(f - step_start_f - 3) * dt_s * 1000.0f;
                    }
                } else {
                    settle_streak = 0;
                }
            }
        }

        if (out_trace) {
            S5FrameTraceRow *tr = &out_trace[f];
            tr->frame_idx  = f;
            tr->t_s        = t_s;
            tr->true_z_m   = wf.subject_z_m;
            tr->lens_z_m   = (wf.lens_diopter > 1e-4f) ? (1.0f / wf.lens_diopter) : 999.0f;
            tr->true_pos   = wf.true_target_pos;
            tr->enc_pos    = obs.encoder_pos;
            tr->err_dof    = wf.err_dof;
            tr->cmd_id     = cmd.cmd_id;
            tr->af_state   = cmd.af_state_dbg;
            tr->dfd_valid  = obs.dfd_valid;
            tr->occ_active = wf.occ_active;
            tr->dfd_tgt    = obs.dfd_tgt_pos;
            tr->z_hf       = obs.zones[obs.active_zone].hf;
            tr->z_lf       = obs.zones[obs.active_zone].lf;
            tr->cdnn_valid = obs.cdnn.valid;
        }
        if (out_sample_y && f == n_frames / 2 && obs.y_plane) {
            memcpy(out_sample_y, obs.y_plane, AFSIM_Y_BYTES);
        }

        prev_lens_d = cur_lens_d;
        prev_step = cur_step;
    }

    if (in_step && !step_settled) step_settle_sum += (float)(n_frames - step_start_f) * dt_s * 1000.0f;
    if (in_step && !step_reacted) step_react_sum += (float)(n_frames - step_start_f) * dt_s * 1000.0f;

    qsort(abs_err, n_frames, sizeof(float), cmp_float);
    out_m->hit_1dof_pct   = 100.0f * (float)hit_1 / (float)n_frames;
    out_m->hit_05dof_pct  = 100.0f * (float)hit_05 / (float)n_frames;
    out_m->rms_dof        = (float)sqrt(sq_err_all / (double)n_frames);
    out_m->p95_dof        = abs_err[(uint32_t)(0.95f * (float)(n_frames - 1))];
    out_m->motion_rms_dof = n_mot > 0 ? (float)sqrt(sq_err_mot / (double)n_mot) : out_m->rms_dof;

    if (step_cnt > 0) {
        out_m->t_react_ms    = step_react_sum / (float)step_cnt;
        out_m->t_settle_ms   = step_settle_sum / (float)step_cnt;
        out_m->wrong_way_pct = 100.0f * (float)step_wrong_cnt / (float)step_cnt;
        out_m->overshoot_dof = step_crossed ? max_overshoot : 0.0f;
    }

    if (n_static > 0) {
        qsort(static_hunt, n_static, sizeof(float), cmp_float);
        out_m->hunt_dof_p90          = static_hunt[(uint32_t)(0.90f * (float)(n_static - 1))];
        float static_sec             = (float)n_static * dt_s;
        out_m->static_travel_dof_s   = (float)(static_dof_travel / (double)static_sec);
        out_m->static_travel_steps_s = (float)(static_step_travel / (double)static_sec);
    }

    if (occ_frames > 0) {
        out_m->occ_false_jump_pct = 100.0f * (float)occ_false / (float)occ_frames;
    }
    out_m->est_cpu_ms = cpu_ms;

    afsim_sensor_free(&sensor);
}

#ifdef AFSIM_BUILD_CLI

typedef struct {
    int ctrl_kind;   /* 0=stock, 1=sony, 2=oracle, 3=candidate_so */
    int is_ood;      /* 0=dev, 1=ood */
    int lens_idx;
    int sc_idx;      /* or ood_idx when is_ood==1 */
    uint32_t seed_off;
    int result_idx;
} BatchJob;

typedef struct {
    BatchJob           *jobs;
    int                 n_jobs;
    int                 next_job;
    pthread_mutex_t     mu;
    S5OpticsMode        opt_mode;
    int                 hw_strict;
    S5EpisodeMetrics   *results;
    S5CandidateCreateFn cand_fn;
} WorkerPool;

static void make_controller_by_kind(int kind, S5CandidateCreateFn cand_fn, S5Controller *out) {
    if (kind == 0)      afsim_make_stock_s5_controller(out);
    else if (kind == 1) afsim_make_sony_pdaf_controller(out);
    else if (kind == 2) afsim_make_physics_oracle_controller(out);
    else if (kind == 3 && cand_fn) {
        S5CandidateController cc;
        memset(&cc, 0, sizeof(cc));
        cand_fn(&cc);
        if (cc.abi_version != AFSIM_CANDIDATE_ABI_VER) {
            fprintf(stderr, "FATAL: Candidate ABI mismatch (got %u, expected %u)\n",
                    cc.abi_version, AFSIM_CANDIDATE_ABI_VER);
            exit(2);
        }
        afsim_wrap_candidate_controller(&cc, out);
    } else {
        afsim_make_stock_s5_controller(out);
    }
}

static void *worker_main(void *arg) {
    WorkerPool *pool = (WorkerPool *)arg;
    for (;;) {
        pthread_mutex_lock(&pool->mu);
        int ji = pool->next_job++;
        pthread_mutex_unlock(&pool->mu);
        if (ji >= pool->n_jobs) break;

        BatchJob j = pool->jobs[ji];
        S5Controller ctrl;
        make_controller_by_kind(j.ctrl_kind, pool->cand_fn, &ctrl);
        if (j.is_ood) {
            S5OodEpisode ood;
            afsim_ood_build_episode(j.sc_idx, &ood);
            afsim_run_episode(&ctrl, &ood.lens, &ood.sc, pool->opt_mode, pool->hw_strict, "ood",
                              j.seed_off, &pool->results[j.result_idx], NULL, NULL);
        } else {
            afsim_run_episode(&ctrl, afsim_get_lens(j.lens_idx), afsim_get_scenario(j.sc_idx),
                              pool->opt_mode, pool->hw_strict, "dev", j.seed_off, &pool->results[j.result_idx], NULL, NULL);
        }
        if (ctrl.destroy) ctrl.destroy(&ctrl);
    }
    return NULL;
}

static void write_json_results(const char *path, const S5EpisodeMetrics *res, int n,
                               double elapsed_s, S5OpticsMode mode, int jobs) {
    FILE *fp = fopen(path, "w");
    if (!fp) { perror("fopen json"); return; }
    uint64_t total_frames = 0;
    for (int i = 0; i < n; i++) total_frames += res[i].num_frames;

    fprintf(fp, "{\n");
    fprintf(fp, "  \"optics_mode\": \"%s\",\n", mode == OPTICS_MODE_2D ? "2d" : "fast");
    fprintf(fp, "  \"threads\": %d,\n", jobs);
    fprintf(fp, "  \"elapsed_s\": %.4f,\n", elapsed_s);
    fprintf(fp, "  \"total_frames\": %llu,\n", (unsigned long long)total_frames);
    fprintf(fp, "  \"sim_fps\": %.1f,\n", elapsed_s > 1e-6 ? (double)total_frames / elapsed_s : 0.0);
    fprintf(fp, "  \"episodes\": [\n");
    for (int i = 0; i < n; i++) {
        const S5EpisodeMetrics *m = &res[i];
        fprintf(fp,
            "    {\"suite\":\"%s\",\"ctrl\":\"%s\",\"lens\":\"%s\",\"scenario\":\"%s\",\"track\":\"%s\","
            "\"hit_1dof\":%.2f,\"hit_05dof\":%.2f,\"rms_dof\":%.3f,\"p95_dof\":%.3f,"
            "\"motion_rms\":%.3f,\"t_react_ms\":%.1f,\"t_settle_ms\":%.1f,"
            "\"wrong_way\":%.1f,\"overshoot_dof\":%.3f,\"hunt_p90\":%.4f,"
            "\"static_dof_s\":%.3f,\"static_steps_s\":%.1f,\"occ_false\":%.1f,"
            "\"cpu_ms\":%.2f,\"dropped\":%u,\"cmd_1d\":%u,\"cmd_1e\":%u,\"cmd_1c\":%u}%s\n",
            m->suite, m->controller_id, m->lens_id, m->scenario_id, m->track,
            m->hit_1dof_pct, m->hit_05dof_pct, m->rms_dof, m->p95_dof,
            m->motion_rms_dof, m->t_react_ms, m->t_settle_ms,
            m->wrong_way_pct, m->overshoot_dof, m->hunt_dof_p90,
            m->static_travel_dof_s, m->static_travel_steps_s, m->occ_false_jump_pct,
            m->est_cpu_ms, m->dropped_frames, m->cmd_1d_cnt, m->cmd_1e_cnt, m->cmd_1c_cnt,
            (i + 1 < n) ? "," : "");
    }
    fprintf(fp, "  ]\n}\n");
    fclose(fp);
}

static void write_trace_csv(const char *path, const S5FrameTraceRow *tr, uint32_t n) {
    FILE *fp = fopen(path, "w");
    if (!fp) { perror("fopen csv"); return; }
    fprintf(fp, "frame,t_s,true_z_m,lens_z_m,true_pos,enc_pos,err_dof,cmd_id,af_state,dfd_valid,occ_active,dfd_tgt,z_hf,z_lf,cdnn_valid\n");
    for (uint32_t i = 0; i < n; i++) {
        fprintf(fp, "%u,%.4f,%.4f,%.4f,%d,%d,%.4f,%u,%u,%u,%u,%d,%u,%u,%u\n",
                tr[i].frame_idx, tr[i].t_s, tr[i].true_z_m, tr[i].lens_z_m,
                tr[i].true_pos, tr[i].enc_pos, tr[i].err_dof,
                tr[i].cmd_id, tr[i].af_state, tr[i].dfd_valid, tr[i].occ_active,
                tr[i].dfd_tgt, tr[i].z_hf, tr[i].z_lf, tr[i].cdnn_valid);
    }
    fclose(fp);
}

int main(int argc, char **argv) {
    S5OpticsMode mode = OPTICS_MODE_FAST;
    int threads = 4;
    int seeds = 1;
    const char *suite = "dev"; /* dev | ood | both */
    const char *lens_filter = "all";
    const char *sc_filter = "all";
    const char *out_json = NULL;
    const char *trace_csv = NULL;
    const char *trace_ctrl = "stock_s5";
    const char *sample_y_path = NULL;
    const char *plugin_so = NULL;
    int include_oracle = 1;
    int hw_strict = 0;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--mode") == 0 && i + 1 < argc) {
            mode = (strcmp(argv[++i], "2d") == 0) ? OPTICS_MODE_2D : OPTICS_MODE_FAST;
        } else if (strcmp(argv[i], "--hw-strict") == 0) {
            hw_strict = 1;
        } else if (strcmp(argv[i], "--suite") == 0 && i + 1 < argc) {
            suite = argv[++i];
        } else if (strcmp(argv[i], "--jobs") == 0 && i + 1 < argc) {
            threads = atoi(argv[++i]);
            if (threads < 1) threads = 1;
            if (threads > 16) threads = 16;
        } else if (strcmp(argv[i], "--seeds") == 0 && i + 1 < argc) {
            seeds = atoi(argv[++i]);
            if (seeds < 1) seeds = 1;
        } else if (strcmp(argv[i], "--lens") == 0 && i + 1 < argc) {
            lens_filter = argv[++i];
        } else if (strcmp(argv[i], "--scenario") == 0 && i + 1 < argc) {
            sc_filter = argv[++i];
        } else if (strcmp(argv[i], "--out-json") == 0 && i + 1 < argc) {
            out_json = argv[++i];
        } else if (strcmp(argv[i], "--trace-csv") == 0 && i + 1 < argc) {
            trace_csv = argv[++i];
        } else if (strcmp(argv[i], "--trace-ctrl") == 0 && i + 1 < argc) {
            trace_ctrl = argv[++i];
        } else if (strcmp(argv[i], "--sample-y") == 0 && i + 1 < argc) {
            sample_y_path = argv[++i];
        } else if (strcmp(argv[i], "--plugin-so") == 0 && i + 1 < argc) {
            plugin_so = argv[++i];
        } else if (strcmp(argv[i], "--no-oracle") == 0) {
            include_oracle = 0;
        }
    }

    void *dlh = NULL;
    S5CandidateCreateFn cand_fn = NULL;
    if (plugin_so) {
        dlh = dlopen(plugin_so, RTLD_NOW | RTLD_LOCAL);
        if (!dlh) {
            fprintf(stderr, "dlopen(%s) failed: %s\n", plugin_so, dlerror());
            return 1;
        }
        cand_fn = (S5CandidateCreateFn)dlsym(dlh, "afsim_create_candidate");
        if (!cand_fn) {
            fprintf(stderr, "dlsym(afsim_create_candidate) failed: %s\n", dlerror());
            return 1;
        }
    }

    if (trace_csv) {
        const S5LensProfile *lp = strcmp(lens_filter, "all") == 0 ? afsim_get_lens(0) : afsim_find_lens(lens_filter);
        const S5ScenarioSpec *sp = strcmp(sc_filter, "all") == 0 ? afsim_get_scenario(0) : afsim_find_scenario(sc_filter);
        if (!lp || !sp) { fprintf(stderr, "Unknown lens or scenario\n"); return 1; }
        int kind = 0;
        if (strcmp(trace_ctrl, "sony_pdaf_ref") == 0) kind = 1;
        else if (strcmp(trace_ctrl, "physics_oracle") == 0) kind = 2;
        else if (cand_fn && strcmp(trace_ctrl, "stock_s5") != 0) kind = 3;

        S5Controller ctrl;
        make_controller_by_kind(kind, cand_fn, &ctrl);
        S5EpisodeMetrics m;
        S5FrameTraceRow *tr = (S5FrameTraceRow *)calloc(sp->num_frames, sizeof(S5FrameTraceRow));
        uint8_t *sy = sample_y_path ? (uint8_t *)calloc(AFSIM_Y_BYTES, 1) : NULL;
        afsim_run_episode(&ctrl, lp, sp, mode, hw_strict, "dev", 0, &m, tr, sy);
        write_trace_csv(trace_csv, tr, sp->num_frames);
        if (sy && sample_y_path) {
            FILE *fy = fopen(sample_y_path, "wb");
            if (fy) { fwrite(sy, 1, AFSIM_Y_BYTES, fy); fclose(fy); }
        }
        printf("TRACE %s | %s | %s | Hit@1DoF=%.1f%% RMS=%.2f DoF\n",
               m.controller_id, m.lens_id, m.scenario_id, m.hit_1dof_pct, m.rms_dof);
        free(tr); free(sy);
        if (ctrl.destroy) ctrl.destroy(&ctrl);
        if (dlh) dlclose(dlh);
        return 0;
    }

    int n_lenses = afsim_get_lens_count();
    int n_sc = afsim_get_scenario_count();
    int n_ood = afsim_ood_get_count();
    int run_dev = (strcmp(suite, "dev") == 0 || strcmp(suite, "both") == 0);
    int run_ood = (strcmp(suite, "ood") == 0 || strcmp(suite, "both") == 0);

    int ctrl_kinds[4];
    int n_ctrls = 0;
    ctrl_kinds[n_ctrls++] = 0;
    ctrl_kinds[n_ctrls++] = 1;
    if (include_oracle) ctrl_kinds[n_ctrls++] = 2;
    if (cand_fn) ctrl_kinds[n_ctrls++] = 3;

    int max_jobs = n_ctrls * ((run_dev ? n_lenses * n_sc : 0) + (run_ood ? n_ood : 0)) * seeds;
    BatchJob *jobs = (BatchJob *)calloc((size_t)(max_jobs + 1), sizeof(BatchJob));
    int n_jobs = 0;
    for (int ci = 0; ci < n_ctrls; ci++) {
        if (run_dev) {
            for (int li = 0; li < n_lenses; li++) {
                const S5LensProfile *lp = afsim_get_lens(li);
                if (strcmp(lens_filter, "all") != 0 && strcmp(lens_filter, lp->id) != 0) continue;
                for (int si = 0; si < n_sc; si++) {
                    const S5ScenarioSpec *sp = afsim_get_scenario(si);
                    if (strcmp(sc_filter, "all") != 0 && strcmp(sc_filter, sp->id) != 0) continue;
                    for (int sd = 0; sd < seeds; sd++) {
                        jobs[n_jobs].ctrl_kind = ctrl_kinds[ci];
                        jobs[n_jobs].is_ood = 0;
                        jobs[n_jobs].lens_idx = li;
                        jobs[n_jobs].sc_idx = si;
                        jobs[n_jobs].seed_off = (uint32_t)sd;
                        jobs[n_jobs].result_idx = n_jobs;
                        n_jobs++;
                    }
                }
            }
        }
        if (run_ood) {
            for (int oi = 0; oi < n_ood; oi++) {
                for (int sd = 0; sd < seeds; sd++) {
                    jobs[n_jobs].ctrl_kind = ctrl_kinds[ci];
                    jobs[n_jobs].is_ood = 1;
                    jobs[n_jobs].lens_idx = -1;
                    jobs[n_jobs].sc_idx = oi;
                    jobs[n_jobs].seed_off = (uint32_t)sd;
                    jobs[n_jobs].result_idx = n_jobs;
                    n_jobs++;
                }
            }
        }
    }

    if (n_jobs == 0) {
        fprintf(stderr, "No matching lens/scenario jobs.\n");
        free(jobs);
        return 1;
    }

    S5EpisodeMetrics *results = (S5EpisodeMetrics *)calloc((size_t)n_jobs, sizeof(S5EpisodeMetrics));
    WorkerPool pool;
    memset(&pool, 0, sizeof(pool));
    pool.jobs = jobs;
    pool.n_jobs = n_jobs;
    pool.opt_mode = mode;
    pool.hw_strict = hw_strict;
    pool.results = results;
    pool.cand_fn = cand_fn;
    pthread_mutex_init(&pool.mu, NULL);

    double t0 = now_sec();
    if (threads == 1) {
        worker_main(&pool);
    } else {
        pthread_t th[16];
        int nt = threads < n_jobs ? threads : n_jobs;
        for (int t = 0; t < nt; t++) pthread_create(&th[t], NULL, worker_main, &pool);
        for (int t = 0; t < nt; t++) pthread_join(th[t], NULL);
    }
    double elapsed = now_sec() - t0;

    uint64_t total_frames = 0;
    for (int i = 0; i < n_jobs; i++) total_frames += results[i].num_frames;
    printf("[afsim] suite=%s mode=%s%s threads=%d episodes=%d frames=%llu elapsed=%.3fs (%.0f sim-fps)\n",
           suite, mode == OPTICS_MODE_2D ? "2d" : "fast", hw_strict ? "+hw_strict" : "", threads, n_jobs,
           (unsigned long long)total_frames, elapsed,
           elapsed > 1e-6 ? (double)total_frames / elapsed : 0.0);

    for (int su = 0; su < 2; su++) {
        const char *stag = (su == 0) ? "dev" : "ood";
        if (su == 0 && !run_dev) continue;
        if (su == 1 && !run_ood) continue;
        printf("\n[%s] %-16s | %8s | %8s | %7s | %7s | %8s | %7s | %6s | %5s\n",
               su == 0 ? "DEV" : "OOD", "Controller", "Hit@1DoF", "Hit@.5D", "RMS_DoF", "Mot_RMS",
               "SettleMs", "Wrong%", "CpuMs", "Drop");
        printf("------+------------------+----------+----------+---------+---------+----------+---------+--------+------\n");
        for (int ci = 0; ci < n_ctrls; ci++) {
            double h1 = 0, h05 = 0, rms = 0, mrms = 0, set_ms = 0, ww = 0, cpu = 0;
            uint64_t drop = 0;
            int cnt = 0, set_cnt = 0;
            char cname[32] = "";
            for (int i = 0; i < n_jobs; i++) {
                if (jobs[i].ctrl_kind != ctrl_kinds[ci]) continue;
                if (strcmp(results[i].suite, stag) != 0) continue;
                const S5EpisodeMetrics *m = &results[i];
                if (!cname[0]) snprintf(cname, sizeof(cname), "%s", m->controller_id);
                h1 += m->hit_1dof_pct;
                h05 += m->hit_05dof_pct;
                rms += m->rms_dof;
                mrms += m->motion_rms_dof;
                cpu += m->est_cpu_ms;
                drop += m->dropped_frames;
                if (m->t_settle_ms > 0.0f) { set_ms += m->t_settle_ms; ww += m->wrong_way_pct; set_cnt++; }
                cnt++;
            }
            if (cnt > 0) {
                printf("      | %-16s | %7.1f%% | %7.1f%% | %7.2f | %7.2f | %8.0f | %6.1f%% | %6.2f | %5llu\n",
                       cname, h1 / cnt, h05 / cnt, rms / cnt, mrms / cnt,
                       set_cnt ? set_ms / set_cnt : 0.0,
                       set_cnt ? ww / set_cnt : 0.0,
                       cpu / cnt, (unsigned long long)(drop / (uint64_t)cnt));
            }
        }
    }

    if (out_json) write_json_results(out_json, results, n_jobs, elapsed, mode, threads);

    pthread_mutex_destroy(&pool.mu);
    free(results);
    free(jobs);
    if (dlh) dlclose(dlh);
    return 0;
}
#endif
