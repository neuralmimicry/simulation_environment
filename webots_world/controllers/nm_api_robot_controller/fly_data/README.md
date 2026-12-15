# Fly muscle-layer data

- `mn_joint_map.csv`: the 21 motor neurons of the current fly network, their muscles, the
  robot joint they move and the command direction. Byte copy of
  `docs/research/drosophila-io-map-2026-12-14/mn_joint_map.csv` in aarnn_rust, checked by
  `scripts/check_aarnn_webots_parity.py`. `scripts/gen_fly_body_tables.py` compiles it into
  `../fly_body_tables.hpp`.

- `sensory_channels.csv`: the sensory channels of the `drosophila_senses_v1` contract (M3):
  one row per channel group with its label pattern, BANC v888/v626 class and male CNS v1.0
  types. Byte copy of `docs/research/drosophila-io-map-2026-12-14/sensory_channels.csv` in
  aarnn_rust (authoritative; naming rule in that directory's README), checked by
  `scripts/check_aarnn_webots_parity.py`. `scripts/gen_fly_body_tables.py` compiles it, with
  the eye model of `body_spec.json`, into `../fly_sense_tables.hpp`.
  Each frame carries at most one spike per channel (1 if the afferent fired since the
  previous frame). The spike trains run on simulated time; the senses probe takes a frame
  every 32 ms of simulated time and repeats exactly, while the fleet controller takes one per
  wall-clock `inference_interval_ms`, so fleet frame contents do not repeat from run to run
  (`../fly_senses.hpp`, ExecPlan D56).

- `mn_outputs_banc.csv`, `mn_outputs_malecns.csv`: one row per output MN of the M4 connectome
  networks (BANC v888: 727, slot 06; male CNS v1.0: 764, slot 09), in network output order:
  label, ids, side, effector, peripheral target (muscle), body DOFs, model muscle units, class
  and confidence. Byte copies of `docs/research/drosophila-network-m4-2026-12-14/{banc,malecns}/
  mn_outputs.csv` in aarnn_rust, checked by `scripts/check_aarnn_webots_parity.py`.
  `scripts/gen_fly_body_tables.py` compiles both into `kMnOutputs` in `../fly_body_tables.hpp`,
  which the `drosophila_mn_muscles_v1` decoder reads to map each `MN:<type>[:<class>]:<L|R|U>:<id>`
  label to its muscle (`../fly_body.hpp`, ExecPlan D58). The networks' channel label files are
  `webots_world/configs/drosophila_{banc,malecns}_bio_channel_labels.json` (same check).

Source: BANC v888 (Bates et al. 2026, Nature 656:957-970, doi:10.1038/s41586-026-10735-w;
data doi:10.7910/DVN/7WTH1N) and the male CNS v1.0 (Berg et al. 2026, Cell 189(18):5504-5526,
doi:10.1016/j.cell.2026.08.015), both CC BY 4.0. Derived tables, research use.
