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

Source: BANC v888 (Bates et al. 2026, Nature 656:957-970, doi:10.1038/s41586-026-10735-w;
data doi:10.7910/DVN/7WTH1N), CC BY 4.0. Derived tables, research use.
