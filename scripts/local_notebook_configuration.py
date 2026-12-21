"""Readable local-notebook settings; all editable values appear once."""
import json
import textwrap


SETTING_DESCRIPTIONS={
    'ROOT_DIR': 'Input dataset folder containing transitions.jsonl and the indexed session metadata folders. Use the processed/augmented folder to train on its permutations.',
    'OUTPUT_DIR': 'Folder for exported .pt/.onnx policies, reports, live training recordings and validation results. It is created when the workflow writes results. Export uses fixed filenames, so choose a new folder for a new run.',
    'RESUME_WEIGHTS': 'Optional exported traffic_policy.pt to initialize from. Empty string starts offline CQL first; a path skips offline CQL and loads those weights. Set RUN_LIVE_TRAINING=True to continue learning. Existing weights: C:/Users/Uokbr/Downloads/cql_weights_v3_run1/traffic_policy.pt. Optimizer and replay start fresh.',
    'RUN_LIVE_TRAINING': 'True runs Native DDQN after loading or offline training. False skips that learning stage even when ONLINE_STEPS is nonzero. Offline CQL can still run per-epoch Native validation when enabled in 3D. No need to edit the Title 6 code.',
    'PROJECT_ROOT': 'Local Traffic_Simulation project folder containing scripts/ and the built build/traffic_training.exe Native runner used for live training and validation.',
    'LIVE_MAP': 'PNG map image for the live Native scenario. Keep it matched to the node and signal files below.',
    'LIVE_METERS_PER_PIXEL': 'Physical map scale in meters per image pixel. Use the same Meters / pixel value shown in Project > Files and map scale when saving the network. Applies to CQL validation, live DDQN and greedy validation. For the current 1024-pixel 4_way map, use 0.08; 1.0 means a different physical map size.',
    'LIVE_NODES': 'The .nodes road network for LIVE_MAP, including lanes, permitted turns, spawn nodes and destinations. Keep LIVE_METERS_PER_PIXEL matched to its authored coordinates; missing manual lane connections produce a warning.',
    'LIVE_SIGNALS': 'The .nodes.signals file containing the scenario traffic lights and their geometry. The observed camera/signal IDs must match the dataset and model layout.',
    'LIVE_GROUPS': 'One zero-based group number per signal in signal-file order, separated by commas. For signals 1-8 here, 0,1,0,1,2,3,2,3 gives four groups with two cameras each. The viewer labels these Groups 1-4.',
    'TRAINING_SEED': 'One integer controlling model initialization, learning samples/exploration and the offline whole-seed data split. It does not set every traffic episode to this seed. Use another value for a separate model-training run.',
    'USE_GPU': 'True uses CUDA when available; otherwise the notebook uses CPU. False explicitly uses CPU. This controls neural-network computation, not the Native traffic physics.',
    'HIDDEN_DIMS': 'Tuple of hidden layer widths in the Q-network, for example (256, 256, 128). More/larger layers use more compute. Keep this architecture compatible with RESUME_WEIGHTS.',
    'CQL_EPOCHS': 'Maximum number of offline CQL epochs over the configured training sample schedule. Early stopping can finish sooner. Skipped when RESUME_WEIGHTS is provided.',
    'CQL_BATCH_SIZE': 'Number of recorded transitions sampled per offline gradient update. This is a learning batch size, not a vehicle count or simulated duration.',
    'CQL_LR': 'Offline optimizer learning rate. Larger values change network weights faster; smaller values make smaller updates.',
    'CQL_ALPHA': 'Weight of the conservative Q-value regularizer in offline CQL. Larger values apply stronger conservative pressure; 0 removes that term. This is not a traffic switch penalty.',
    'CQL_TEMP': 'Positive temperature used in the conservative log-sum-exp Q-value term. It changes that regularizer, not random-action exploration. Normally leave at 1.0.',
    'CQL_SAMPLING': 'uniform samples the recorded training rows uniformly. decision_balanced resamples to expose more states with legal requests, using CQL_DECISION_FRACTION. Recorded actions, rewards and safety masks remain unchanged.',
    'CQL_DECISION_FRACTION': 'Target fraction between 0 and 1 of sampled offline rows with a legal group request, used only with decision_balanced sampling. 0.75 means about 75%; it is not a forced switching probability.',
    'EARLY_STOPPING_PATIENCE': 'Stop offline CQL after this many validation checks without improvement. Native epoch validation selects by traffic cost; otherwise selection uses held-out TD. Checks happen each epoch with interval 1 or TD-only training. 0 disables early stopping.',
    'GAMMA': 'Discount factor per simulated second, between 0 and 1. Future values use GAMMA raised to elapsed seconds, including all safety-timer time. Values nearer 1 place more weight on later outcomes.',
    'TAU': 'Fraction of online-network parameters copied into the target network after an update, in (0, 1]. Smaller values make the target change more slowly; 1 copies it fully.',
    'GRAD_CLIP': 'Positive maximum gradient norm used in offline and live updates to limit unusually large parameter updates. It does not cap traffic waits or rewards.',
    'ONLINE_STEPS': 'Total Native environment decisions across all live episodes. 0 skips live learning. A decision can include a long timer sequence or a short selection, so steps are not simulated or wall-clock seconds.',
    'ONLINE_DURATION': 'Simulated seconds per live training episode, before traffic resets and the next episode settings are sampled. This is separate from the total ONLINE_STEPS budget.',
    'ONLINE_BATCH_SIZE': 'Number of replay transitions sampled per live optimizer update. Compatible offline rows may share the batch; old-controller/reward rows are excluded when contracts differ.',
    'ONLINE_LR': 'Optimizer learning rate during live DDQN fine-tuning. It is independent of CQL_LR.',
    'REPLAY_CAPACITY': 'Maximum number of live transitions retained in replay memory. Once full, older entries are replaced. This does not generate extra experience or increase ONLINE_STEPS.',
    'ONLINE_EPSILON_START': 'Initial probability of choosing a random legal action when alternatives exist during live training. 0.5 means 50%. Required holds remain required, and validation always uses 0 exploration.',
    'ONLINE_EPSILON_END': 'Final random-legal-action probability after the exploration decay. 0.05 means 5%. Used during training, not greedy validation or deployed inference.',
    'ONLINE_EPSILON_DECAY_FRACTION': 'Fraction of ONLINE_STEPS over which epsilon moves linearly from START to END. With 4000 steps and 0.8, it reaches END around step 3200.',
    'ONLINE_PROGRESS_INTERVAL': 'Print and log live progress every this many environment steps, plus the first and final step. Results go to live_progress.jsonl; this is separate from the validation interval.',
    'ONLINE_REWARD_PROFILE': 'Live reward definition. sum_max_wait_v3 integrates camera-visible stopped-vehicle seconds plus squared maximum-wait urgency. dataset retains the recorded profile; mean_max_wait_v2, max_wait_v1 and legacy support older objectives.',
    'ONLINE_LATE_SELECTION': 'True uses compatible green-history inputs to choose the next green after the full clearance sequence. False commits the target earlier. Tg, yellow, Tr, fixed order and required maximum-red service still apply.',
    'ONLINE_SWITCH_PENALTY': 'Extra cost per actual light switch, in addition to waiting costs. 0 adds no switch penalty. It does not remove delay incurred during Tg, yellow or Tr.',
    'ONLINE_RANDOMIZE_MAX_VEHICLES': 'True samples an integer vehicle cap between MIN and MAX at every episode reset. False uses ONLINE_MAX_VEHICLES as a fixed cap. It does not reset traffic at every action.',
    'ONLINE_MIN_VEHICLES': 'Smallest simultaneous-vehicle cap eligible for per-episode randomization. Used only when ONLINE_RANDOMIZE_MAX_VEHICLES=True. Must be at least 1 and no greater than MAX.',
    'ONLINE_MAX_VEHICLES': 'Largest simultaneous-vehicle cap during randomized training, or the fixed cap when randomization is off. This limits active vehicles, not the total completed vehicles in an episode.',
    'ONLINE_RANDOMIZE_SEED': 'True draws a new unused simulation seed at every live episode/reset, excluding reserved validation/test seeds. False repeats ONLINE_SIMULATION_SEED for every episode.',
    'ONLINE_SIMULATION_SEED': 'Starting seed for the generator of episode settings and random simulation seeds. With RANDOMIZE_SEED=True this initializes a repeatable sequence of different seeds; otherwise it is the actual simulation seed used every episode.',
    'ONLINE_MIN_RATE': 'Lower bound for random non-quiet spawn rates at each spawn node, in vehicles/second. A separate quiet-node probability can set a rate to zero.',
    'ONLINE_MAX_RATE': 'Upper bound for random per-node spawn rates, in vehicles/second. Nodes can receive different rates; this is not a single network-wide arrival rate.',
    'ONLINE_RATE_CHANGE_MIN': 'Minimum simulated seconds between randomized spawn-rate changes. Used with ONLINE_RATE_CHANGE_MAX to sample change intervals.',
    'ONLINE_RATE_CHANGE_MAX': 'Maximum simulated seconds between randomized spawn-rate changes. Must be at least ONLINE_RATE_CHANGE_MIN.',
    'ONLINE_ZERO_PROBABILITY': 'Probability of assigning zero traffic when a spawn-node demand rate is sampled. 0.15 means a 15% quiet-node probability; it does not remove existing vehicles.',
    'ONLINE_SPEED_MEANS_M_S': 'Five comma-separated desired-speed means in metres/second: Bike, Motorbike, Car, Truck, Bus. Divide km/h by 3.6 to convert. Road limits and traffic can reduce actual speeds.',
    'ONLINE_SPEED_STDDEVS_M_S': 'Five comma-separated desired-speed standard deviations in metres/second, in the same vehicle-kind order. A value of 0 removes sampling spread for that kind.',
    'ONLINE_RANDOMIZE_SPEED': 'True samples one speed multiplier per training episode and applies it to the configured means and standard deviations. False uses multiplier 1. Validation uses the base profiles for repeatability.',
    'ONLINE_SPEED_FACTOR_MIN': 'Smallest per-episode speed multiplier, used only when ONLINE_RANDOMIZE_SPEED=True. For example 0.8 scales the speed-profile parameters to 80%.',
    'ONLINE_SPEED_FACTOR_MAX': 'Largest per-episode speed multiplier, used only when ONLINE_RANDOMIZE_SPEED=True. Must be at least MIN; 1.2 scales the parameters to 120%.',
    'ONLINE_ROAD_SPEED_LIMIT_M_S': '0 preserves authored road speed limits. A positive value overrides all live road limits in metres/second; it also applies to validation.',
    'ONLINE_REMOVE_STOPPED_OPEN_JUNCTIONS': 'True enables cleanup of vehicles stopped inside open junctions for the configured timeout. Cleanup removals are logged separately from completed trips. This is not deletion of ordinary red-light queues.',
    'ONLINE_OPEN_JUNCTION_TIMEOUT_S': 'Stationary seconds inside an open junction before enabled cleanup removes the vehicle. Default 3 seconds. Used only when ONLINE_REMOVE_STOPPED_OPEN_JUNCTIONS=True.',
    'VALIDATION_ENABLED': 'Master switch for separate greedy Native traffic measurements. CQL uses its epoch interval; live DDQN uses its step interval when that stage is enabled. Validation performs no learning and adds simulator runtime.',
    'CQL_VALIDATION_EVERY_EPOCHS': 'Native validation interval during offline CQL. 1 measures waiting/throughput after every epoch; larger values run on the first epoch, each interval, and the final epoch. 0 disables it. Uses the dataset controller/reward and selects the lowest validation traffic cost.',
    'SHOW_TRAINING_PLOTS': 'True updates performance graphs inline in a notebook as episodes/validation checkpoints finish and at progress intervals. False hides inline updates. PNG graphs and CSV metrics are still saved to OUTPUT_DIR.',
    'VALIDATION_EVERY_STEPS': 'Number of live environment decisions between greedy simulator checks. Each check runs every configured validation seed and saves verified policy weights under OUTPUT_DIR/checkpoints/. 0 disables these checks and their checkpoint exports even if VALIDATION_ENABLED is True.',
    'VALIDATION_SEEDS': 'Comma-separated list of fixed simulation seeds used at every validation checkpoint. Keep them separate from offline training/final test seeds; they are reserved from live training. Do not randomize this list between checkpoint checks.',
    'VALIDATION_DURATION': 'Simulated seconds per validation seed per checkpoint. Three seeds and 600 seconds mean three separate 600-second episodes, with additional computation but no added training steps.',
    'VALIDATION_MAX_VEHICLES': 'Fixed simultaneous-vehicle cap for every validation episode. It does not change the training MIN/MAX cap range in 3C; use a cap representative of the intended deployment.',
    'RESTORE_BEST_VALIDATED_WEIGHTS': 'True restores the checkpoint with the lowest average physical reward cost per simulated second across validation seeds before Title 8 exports. Step 0 can win if later training is worse. False exports the final live step; ignored when validation is disabled.',
}


def configuration_cells(values=None):
    values=values or {}
    # UI name, TrainConfig field, default. The helper class only defines defaults;
    # these visible cells are the single source of settings for a notebook run.
    sections=[('configuration-files','3A. Files and live-training switch',[
        ('ROOT_DIR','root_dir','C:/Users/Uokbr/Downloads/dataset 1292026 processed'),
        ('OUTPUT_DIR','output_dir','C:/Users/Uokbr/Downloads/cql_weights_v3_run2'),('RESUME_WEIGHTS','resume_weights',''),
        ('RUN_LIVE_TRAINING',None,False),('PROJECT_ROOT','project_root','D:/whateveraboutit/Traffic_Simulation'),
        ('LIVE_MAP','live_map','D:/whateveraboutit/Traffic_Simulation/Map/4_Lanes.png'),
        ('LIVE_METERS_PER_PIXEL','live_meters_per_pixel',1.),
        ('LIVE_NODES','live_nodes','D:/whateveraboutit/Traffic_Simulation/Map/4_Lanes.nodes'),
        ('LIVE_SIGNALS','live_signals','D:/whateveraboutit/Traffic_Simulation/Map/4_Lanes.nodes.signals'),
        ('LIVE_GROUPS','live_groups','0,1,0,1,2,3,2,3')],
        'Set ROOT_DIR and OUTPUT_DIR. Leave RESUME_WEIGHTS empty to train CQL first.\n'
        'To fine-tune an exported .pt policy, set RESUME_WEIGHTS and RUN_LIVE_TRAINING=True.\n'
        'RUN_LIVE_TRAINING=False runs offline CQL only. No uncommenting in Title 6 is needed.\n'
        'Use a separate output folder to retain earlier exports for comparison.\n'
        'Live training and validation always use Native; no SUMO runtime is required.\n'
        'Live paths and LIVE_METERS_PER_PIXEL select the local simulator scenario; LIVE_GROUPS uses zero-based group numbers.'),
        ('configuration-offline','3B. Offline CQL and shared learning settings',[
        ('TRAINING_SEED','seed',42),('USE_GPU',None,True),('HIDDEN_DIMS','hidden_dims',(256,256,128)),
        ('CQL_EPOCHS','cql_epochs',200),('CQL_BATCH_SIZE','cql_batch_size',128),('CQL_LR','cql_lr',.0002),
        ('CQL_ALPHA','cql_alpha',.12),('CQL_TEMP','cql_temp',1.),('CQL_SAMPLING','cql_sampling','decision_balanced'),
        ('CQL_DECISION_FRACTION','cql_decision_fraction',.75),('EARLY_STOPPING_PATIENCE','patience',25),
        ('GAMMA','gamma',.99),('TAU','tau',.005),('GRAD_CLIP','grad_clip',5.)],
        'CQL settings affect offline training. RESUME_WEIGHTS skips that stage.\n'
        'TRAINING_SEED controls model initialization, sampling and the offline data split.\n'
        'It does not force traffic episodes to use that seed. Change it for a separate model-training run.\n'
        'GAMMA discounts per simulated second, including safety timers.\n'
        'CQL_SAMPLING: decision_balanced or uniform. GPU is optional.'),
        ('configuration-live','3C. Live DDQN and randomized training traffic',[
        ('ONLINE_STEPS','online_steps',4000),('ONLINE_DURATION','online_duration',600.),
        ('ONLINE_BATCH_SIZE','online_batch_size',128),('ONLINE_LR','online_lr',.0001),('REPLAY_CAPACITY','replay_capacity',20000),
        ('ONLINE_EPSILON_START','online_epsilon_start',.5),('ONLINE_EPSILON_END','online_epsilon_end',.05),
        ('ONLINE_EPSILON_DECAY_FRACTION','online_epsilon_decay_fraction',.8),('ONLINE_PROGRESS_INTERVAL','online_progress_interval',1000),
        ('ONLINE_REWARD_PROFILE','online_reward_profile','sum_max_wait_v3'),('ONLINE_LATE_SELECTION','online_late_selection',True),
        ('ONLINE_SWITCH_PENALTY','online_switch_penalty',0.),
        ('ONLINE_RANDOMIZE_MAX_VEHICLES','online_randomize_max_vehicles',True),('ONLINE_MIN_VEHICLES','online_min_vehicles',1),
        ('ONLINE_MAX_VEHICLES','online_max_vehicles',100),('ONLINE_RANDOMIZE_SEED','online_randomize_seed',True),
        ('ONLINE_SIMULATION_SEED','online_seed',42),('ONLINE_MIN_RATE','online_min_rate',.02),('ONLINE_MAX_RATE','online_max_rate',.8),
        ('ONLINE_RATE_CHANGE_MIN','online_rate_change_min',90.),('ONLINE_RATE_CHANGE_MAX','online_rate_change_max',150.),
        ('ONLINE_ZERO_PROBABILITY','online_zero_probability',.15),
        ('ONLINE_SPEED_MEANS_M_S','online_speed_means','5.555,6.111,5.555,5.555,5.555'),
        ('ONLINE_SPEED_STDDEVS_M_S','online_speed_stds','0.6,2,0.5,0.5,0.3'),('ONLINE_RANDOMIZE_SPEED','online_randomize_speed',False),
        ('ONLINE_SPEED_FACTOR_MIN','online_speed_factor_min',.8),('ONLINE_SPEED_FACTOR_MAX','online_speed_factor_max',1.2),
        ('ONLINE_ROAD_SPEED_LIMIT_M_S','online_road_speed_limit',0.),
        ('ONLINE_REMOVE_STOPPED_OPEN_JUNCTIONS','online_remove_stopped_open_junctions',True),
        ('ONLINE_OPEN_JUNCTION_TIMEOUT_S','online_open_junction_timeout_s',3.)],
        'Used only when RUN_LIVE_TRAINING=True and ONLINE_STEPS>0.\n'
        'ONLINE_STEPS counts environment decisions across episodes, not simulated seconds.\n'
        'ONLINE_DURATION is simulated seconds per training episode. Randomization happens at reset.\n'
        'ONLINE_RANDOMIZE_SEED=True chooses a fresh unused simulation seed for every episode.\n'
        'ONLINE_SIMULATION_SEED initializes that reproducible sequence; it is not the seed of every episode.\n'
        'With ONLINE_RANDOMIZE_SEED=False, every episode uses ONLINE_SIMULATION_SEED instead.\n'
        'Actual episode seeds are saved in live_episode_settings.jsonl and training_report.json.\n'
        'The MIN/MAX vehicle values bound randomized caps; with randomization off, MAX is the fixed cap.\n'
        'Rates are vehicles/second/node; change intervals are seconds.\n'
        'Speeds are m/s in Bike, Motorbike, Car, Truck, Bus order. Road limit 0 preserves map limits.'),
        ('configuration','3D. Greedy simulator validation and apply all settings',[
        ('VALIDATION_ENABLED',None,True),('CQL_VALIDATION_EVERY_EPOCHS','cql_validation_interval',1),
        ('SHOW_TRAINING_PLOTS','show_training_plots',True),('VALIDATION_EVERY_STEPS','online_validation_interval',1000),
        ('VALIDATION_SEEDS','online_validation_seeds','10001,10002,10003'),
        ('VALIDATION_DURATION','online_validation_duration',600.),('VALIDATION_MAX_VEHICLES','online_validation_max_vehicles',70),
        ('RESTORE_BEST_VALIDATED_WEIGHTS','online_restore_best_validation',True)],
        'Title 6 measures offline CQL epochs and live DDQN checkpoints using actual Native rollouts.\n'
        'Per-epoch traffic measurements add simulator runtime; set the CQL interval to 0 for TD-only offline training.\n'
        'Validation uses a separate simulator with exploration=0 and performs no learning.\n'
        'Keep these seeds fixed across checkpoints and separate from training and final test seeds.\n'
        'Each seed runs for VALIDATION_DURATION seconds with a fixed VALIDATION_MAX_VEHICLES cap.\n'
        'Spawn bounds, base vehicle speeds, cleanup, timers and cameras match the live-training settings.\n'
        'Training speed-factor randomization is off during validation for repeatable comparisons.\n'
        'RESTORE_BEST_VALIDATED_WEIGHTS selects the lowest average physical reward cost per second.\n'
        'Title 8 exports that selected model. Results: OUTPUT_DIR/live_validation.jsonl.\n'
        'Live validation also saves verified policies under OUTPUT_DIR/checkpoints/.\n'
        'If training fails, keep the kernel alive; see README.md for saving the current q_net.')]
    result=[dict(cell_type='markdown',id='settings-guide',metadata={},source=[
        '## Start here: training settings\n\n',
        'Edit and run **3A → 3B → 3C → 3D**, then run **4 → 5 → 6 → 7 → 8**. Run setup/helpers first after restarting the kernel. Cell 3D applies the settings; rerun it after changing the earlier configuration cells.\n\n',
        '| Cell | What to change |\n| --- | --- |\n',
        '| 3A | Dataset/output paths, resume weights, live-training switch and scenario files |\n',
        '| 3B | Offline CQL and shared learning settings |\n',
        '| 3C | Live DDQN budget, exploration and randomized traffic |\n',
        '| 3D | Separate greedy simulator validation and best-checkpoint selection |\n\n',
        'Validation is part of this **local notebook**, not the simulation UI’s Training data section. '
        'It adds simulator runtime but no training steps. The Colab edition remains offline-only.\n'])]
    bindings=[]
    for identifier,title,fields,notes in sections:
        lines=[f'#@title {title}\n']+[f'# {line}\n' for line in notes.splitlines()]+['\n']
        for ui,field,default in fields:
            lines += ['# '+line+'\n' for line in textwrap.wrap(ui+': '+SETTING_DESCRIPTIONS[ui],width=99,break_long_words=False,break_on_hyphens=False)]
            value=values.get(field or ui,default)
            literal=json.dumps(value,ensure_ascii=False) if isinstance(value,str) else repr(value)
            kind='boolean' if isinstance(value,bool) else 'integer' if isinstance(value,int) else 'number' if isinstance(value,float) else 'string'
            form=f' #@param {{type:"{kind}"}}' if not isinstance(value,(tuple,list)) else ''
            lines.append(f'{ui} = {literal}{form}\n\n')
            if field:bindings.append((field,ui))
        result.append(dict(cell_type='code',id=identifier,metadata={},execution_count=None,outputs=[],source=lines))
    lines=result[-1]['source']
    lines+=['\n# Apply settings. Rerun this cell after editing/running 3A, 3B or 3C.\n','cfg = TrainConfig(\n']
    lines += [f'    {field}={ui},\n' for field,ui in bindings]
    lines += ["    device='cuda' if USE_GPU and torch.cuda.is_available() else 'cpu',\n",')\n',
              'if not VALIDATION_ENABLED: cfg.online_validation_interval = cfg.cql_validation_interval = 0\n',
              'if not math.isfinite(cfg.online_duration) or cfg.online_duration <= 0:\n',
              "    raise ValueError('ONLINE_DURATION must be positive simulated seconds per episode')\n",
              'set_seed(cfg.seed)\n',"if cfg.device == 'cpu': torch.set_num_threads(1)\n",'device = torch.device(cfg.device)\n',
              "print('Device:', device, '| Live DDQN:', RUN_LIVE_TRAINING and cfg.online_steps > 0)\n",
              "print('Output:', cfg.output_dir)\n",
              "print('Training RNG/data-split seed:', cfg.seed, '| Random episode seeds:', cfg.online_randomize_seed, '| Episode seed base:', cfg.online_seed)\n",
              "print('Live vehicle caps:', cfg.online_min_vehicles, '..', cfg.online_max_vehicles, '| Validation cap:', cfg.online_validation_max_vehicles)\n",
              "print('Greedy validation interval:', cfg.online_validation_interval, '| Seeds:', cfg.online_validation_seeds)\n"]
    return result
