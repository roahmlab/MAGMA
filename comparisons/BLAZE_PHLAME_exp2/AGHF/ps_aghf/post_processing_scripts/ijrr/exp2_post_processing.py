import pandas as pd
import numpy as np
import ipdb

# fp = "/mnt/ws-frb/projects/PHLAME/IJRR_BLAZE_experiment_2_gs_stopping_criteria_RUN_1/blaze_ijrr_kinova_gs_exp2_csv/result_blaze_ijrr_kinova_gs_exp2_fwd_success.csv"

# ph1-ph2 small grid
# fp = "/mnt/ws-frb/projects/PHLAME/IJRR_BLAZE_experiment_2_gs_stopping_criteria_RUN_2_ph1_ph2/blaze_ijrr_kinova_gs_exp2_csv/result_blaze_ijrr_kinova_gs_exp2_fwd_success.csv"

# ph1-ph2 larger grid 18000
fp = "/mnt/ws-frb/projects/PHLAME/IJRR_BLAZE_experiment_2_gs_stopping_criteria_RUN_2_ph1_ph2_big_grid/blaze_ijrr_kinova_gs_exp2_csv/result_blaze_ijrr_kinova_gs_exp2_fwd_success.csv"


df = pd.read_csv(fp)

# scenario_names_easy = [s for s in df['scenario_name'].unique().tolist() if 'scenario_e' in s]
# df = df[ df['scenario_name'].isin(scenario_names_easy) ]

# Add column for success criteria

df['all_success_fwd'] = (df['post_fwd_sim_constraint_checker_obs'] == 1) & (df['post_fwd_sim_constraint_checker_state'] == 1) & (df['post_fwd_sim_constraint_checker_input'] == 1)
# df['all_success_fwd'] =  (df['post_fwd_sim_constraint_checker_state'] == 1) & (df['post_fwd_sim_constraint_checker_input'] == 1)

df['success_obs_st'] = 1.0 * ( (df['post_fwd_sim_constraint_checker_obs'] == 1) & (df['post_fwd_sim_constraint_checker_input'] == 1) )
# s_truncate_ph1, s_truncate_ph2
cols_pset = ['p', 'k', 'k_ph1', 'c_cons_obs_ph2', 'k_cons_obs_ph2', 'c_cons_state_ph2', 'k_cons_state_ph2',
             'c_cons_input_ph2', 'k_cons_input_ph2', 'c_cons_obs_ph1', 'k_cons_obs_ph1', 'c_cons_state_ph1',
             'k_cons_state_ph1', 'c_cons_input_ph1', 'k_cons_input_ph1', 's_max']

cols_filter = ['post_fwd_sim_constraint_checker_obs', 'post_fwd_sim_constraint_checker_state', 
               'post_fwd_sim_constraint_checker_input']

cols_ph2 = ['post_ph2_constraint_checker_obs', 'post_ph2_constraint_checker_state',
            'post_ph2_constraint_checker_input']

pct_fwd = ['average_state_percentage_violation', 'average_obs_sph_vio', 'inf_norm', 't_solve']

res_fwd = df.groupby(cols_pset).agg({ c: 'sum' for c in cols_filter }).reset_index()
res_ph2 = df.groupby(cols_pset).agg({ c: 'sum' for c in cols_ph2 }).reset_index()

succ_fwd = df.groupby(cols_pset).agg({'all_success_fwd': 'sum', 'average_obs_sph_vio': 'mean'}).reset_index()


res_state_fwd = df.groupby(cols_pset).agg({'average_state_percentage_violation': 'mean'}).reset_index()
res_state_ph2 = df.groupby(cols_pset).agg({'post_ph2_average_state_vio_percentage': 'mean'}).reset_index()


grouped = df.groupby(cols_pset).agg({ 'average_state_percentage_violation': 'mean', 'average_obs_sph_vio': 'mean', 'post_fwd_sim_constraint_checker_input': 'sum', 'inf_norm': 'mean'})
grouped['state_obs'] = grouped['average_state_percentage_violation'] + grouped['average_obs_sph_vio']

grouped_succ = grouped[ grouped['post_fwd_sim_constraint_checker_input'] == 20].reset_index()

# Filtering
REQUIRED_SCENARIOS = 20 

df_f = df[(df['post_fwd_sim_constraint_checker_input'] == 1) &
          (df['inf_norm'] < 0.05) & 
          (df['average_state_percentage_violation'] < 0.053)].copy()

pset_to_nscen = df_f.groupby(cols_pset)['scenario_name'].nunique()
valid_psets_idx = pset_to_nscen[pset_to_nscen == REQUIRED_SCENARIOS].index

df_f = (
    df_f
    .set_index(cols_pset)
    .loc[valid_psets_idx]
    .reset_index()
)

df_f['min_vio'] = df_f[['average_state_percentage_violation', 'average_obs_sph_vio']].min(axis=1)

ranked = (
    df_f
    .groupby(cols_pset, as_index=False)
    .agg(
        scenarios=('scenario_name', 'nunique'),  # should be 20 for all kept psets
        min_of_mins=('min_vio', 'min'),          # primary ranking key
        mean_of_mins=('min_vio', 'mean'),        # helpful tiebreaker
        median_of_mins=('min_vio', 'median'),
        worst_case=('min_vio', 'max')
    )
    .sort_values(['min_of_mins', 'mean_of_mins', 'median_of_mins'], ascending=True, kind='mergesort')
    .reset_index(drop=True)
)

ranked.insert(0, 'rank', np.arange(1, len(ranked) + 1))

f = ranked[cols_pset].iloc[0].to_dict()

print( df[df[list(f)].eq(pd.Series(f)).all(axis=1)][pct_fwd] )
ipdb.set_trace()