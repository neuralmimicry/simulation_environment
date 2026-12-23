# Webots R2027a

This repository targets Webots R2027a. The world files, PROTOs and controllers
were converted from R2025a. aarnn_rust holds the authoritative robot PROTOs
and species worlds; its `feat/webots-r2027a` branch makes the same conversion.

## Which Webots build

The target is the neuralmimicry fork's R2027a build, which adds simulated
acoustics:

- release `nm-r2027a-acoustics-5` of neuralmimicry/webots (acoustics-1 plus
  the Hinge2Joint second-axis stop fixes, the joint position unwrap fix, the
  ODE factorization fix for light bodies, lower per-step cost, controller
  waits without polling and the Supervisor physics pause);
- assets `webots-nm-R2027a-x86_64.tar.xz`, `webots-nm-R2027a-aarch64.tar.xz`
  and `webots-nm-R2027a-x86_64-ubuntu26.04.tar.xz`, each with a `.sha256`;
- image `ghcr.io/neuralmimicry/webots-nm:nm-r2027a-acoustics-5`.

Until that release exists, CI uses stock Cyberbotics R2027a
(`webots-R2027a-x86-64.tar.bz2`, SHA-256
`4212cf2f548e1299337bc861d1034bcdf8aca75b6e7600842f82446b7cf2be53`).
Stock R2027a loads every world, but its microphones return no audio. To
switch CI to the fork, change `WEBOTS_TARBALL_URL` and `WEBOTS_TARBALL_SHA256`
in `.github/workflows/ci.yml`.

Controllers must be built against the same Webots release that runs them. The
libController protocol changed in R2025b (cyberbotics/webots#7080), so an
R2025a controller cannot talk to R2027a, and an R2027a controller cannot talk
to R2025a.

## Installing the engine on the fleet hosts

The `webots_shared_world` role installs Webots in one of three ways, chosen
by `simulation_environment_webots_install_method`:

| Method | What it installs | `WEBOTS_HOME` |
|---|---|---|
| `apt` (default, legacy) | The Cyberbotics APT package, unpinned | `/usr/local/webots` |
| `deb` | One pinned `.deb`, by default R2025a (`webots_2025a_amd64.deb`, SHA-256 `6253d58c…0b0657`). It is cached in `/var/cache/neuralmimicry/webots`, installed with apt and held. | `/usr/local/webots` |
| `tarball` | The fork's release tarball, pinned by `simulation_environment_webots_tarball_sha256`, unpacked into `/opt/webots-nm/R2027a-acoustics-5` | `/opt/webots-nm/current`, a symlink to that directory |

Each method makes the role check these things before it changes the service:

- the world content declares `simulation_environment_webots_version`;
- the engine at `WEBOTS_HOME` reports that same release in
  `resources/version.txt`;
- a tarball has its SHA-256 pinned, so the role never installs an unpinned
  build;
- a deployment that changes the engine release does not also ask to keep the
  saved world snapshot (`simulation_environment_webots_preserve_runtime_viewpoint`).

The role records, in `controller-builds/` under the service home, the engine
build each controller was compiled against and a fingerprint of its sources:
every file in the controller directory except the build output, plus the
AARNN headers. When either changes, the role runs `make clean` first.
libController's protocol differs between releases, and make cannot see a
header that the previous build's dependency files do not list. A rollback to
an older source tree also rebuilds from clean, with no manual step. In tarball mode an APT-installed `webots` package is held, not
removed. The R2025a engine therefore stays at `/usr/local/webots`, and a
rollback needs no download.

The site playbook in swarmhpc (`continuum_tenant_webots_site.yml`) picks the
method and its pins. The cutover runbook for sm00 lives there, at
`docs/runbooks/webots-r2027a-sm00-cutover.md`.
`ansible/tests/webots_install_vars.yml` checks how the pins and paths resolve,
and that the install tasks refuse an unpinned or mismatched engine. CI runs
it.

## What the conversion changed

| Change in Webots | Effect on our content | What we did |
|---|---|---|
| Files whose header says R2025b or later no longer convert a default-scale `Transform` to a `Pose` when they load. A `Transform` may not contain a Solid, device, joint or light (#7065). | Our worlds and PROTOs relied on that conversion. | Generators write `Pose` wherever the scale is 1 1 1. The other files were converted with `scripts/webots_content_upgrade.py`, which ports R2025a's exact load-time rule. A `Transform` with a real scale stays a `Transform`. |
| PBR diffuse lighting grew with intensity squared. It now grows linearly (#7036). | With unchanged intensities, every light between 0 and 1 would look brighter. This would change what the robot cameras feed the networks. | Light intensities are retuned (next section). |
| `EXTERNPROTO` URLs and headers name a release. | All of them said R2025a. | Headers are now `#VRML_SIM R2027a utf8`, and upstream URLs point at `cyberbotics/webots/R2027a`. |
| The C API takes stdbool `bool` (#6980). | aarnn_rust's Rust bindings declared those arguments as `c_char`. | aarnn_rust's `adapters/webots/src/native.rs` now uses `bool`. |
| Contact-point tracking honours its sampling period (#7066). | None for these controllers. | Noted only. |

The NAO model is unchanged: apart from its header line, `Nao.proto` in R2027a
is byte-identical to R2025a. The device facts in `nao-shared-snn-embodiment.md`
still hold, as do the NAO motion files the controller loads. The networks
generated from the model are also unchanged, apart from their provenance
fields.

## Light mapping (R2025a to R2027a)

The R2025a shader multiplied the diffuse term by the light intensity twice. The
specular term was multiplied once. R2027a multiplies both once:

```text
R2025a:  colour = NdotL * lightColour * (I * diffuse + specular) * I
R2027a:  colour = NdotL * lightColour * (diffuse + specular) * I
```

Distance attenuation and spot falloff are applied outside this term in both
releases. Image-based lighting, emissive colour and Phong materials are
unchanged. Every material we use is PBR.

The mapping keeps the diffuse response exactly:

- `PointLight`, `SpotLight` and `DirectionalLight`: `I_R2027a = I_R2025a²`.
- `TexturedBackgroundLight` sets its directional light to `B * luminosity`,
  where `B` is the texture's base intensity. So
  `luminosity_R2027a = B * luminosity_R2025a²`.
- An intensity of 0 or 1 stays the same.

Values in our content:

| Where | R2025a | R2027a |
|---|---|---|
| `NM_DAYLIGHT` and the other key `DirectionalLight`s (shared, multi and NAO worlds) | 1.05 | 1.1025 |
| `TexturedBackgroundLight` `noon_cloudy_countryside` (B = 3.0) | 0.62 | 1.1532 |
| Habitat lamps, room fill light, embodiment worlds' `PointLight` | 0.8 | 0.64 |
| NAO play-area lamp (`NM_PLAY_LAMP_LIGHT`) | 0.6 | 0.36 |
| Multi-world zone lights | 0.55, 0.42 | 0.3025, 0.1764 |
| Dock beacon (`NM_PLAY_DOCK_LIGHT`), at rest | 0.05 | 0.0025 |
| Supervisor day-night cycle (`NM_DAYLIGHT`), at run time | 0.20 to 1.00 | 0.04 to 1.00 |
| Supervisor dock beacon ramp, at run time | 0.05 to 0.65 | 0.0025 to 0.4225 |
| Showcase lights in `build_webots_multi_world.py` (not in a committed world) | 11.0, 9.0 | 121, 81 |
| aarnn_rust `drosophila_original` background light (`mountains`, B = 2.7) | 1.0 (default) | 2.7 |

Run time: the ecology supervisor's day-night cycle and dock beacon pass
their R2025a values through `light_response.hpp`. It squares them when
`WEBOTS_VERSION` names R2025b or later, and also when the variable is unset,
since this repository targets R2027a. It leaves them unchanged on R2025a, so
a rollback to R2025a lights the same way as before.

Limits of the mapping:

- The specular term was linear in R2025a and is still linear, so it changes by
  the factor `I_R2025a`. For dielectric materials it is a small part of the
  image: with roughness around 0.7, a highlight's peak brightness moves by
  less than 10 %. Elsewhere on the surface the image is unchanged.
- Fully metallic materials have no diffuse term, so they also change by
  `I_R2025a`. Under the 0.8 lamps they render 20 % darker, and under the 1.05
  daylight 5 % brighter. Our metals: the 92 materials per Drosophila PROTO and
  13 in the shared world that keep `PBRAppearance`'s default metalness of 1.
- `TexturedBackground` luminosity (the image-based light) is unchanged, as
  Webots did not change it.

## The conversion tool

`scripts/webots_content_upgrade.py` converts and checks Webots files. The same
script is in aarnn_rust.

```bash
# Convert hand-written worlds, project files and PROTOs in place.
python scripts/webots_content_upgrade.py --retune-lights path/to/file.wbt ...

# Fail on anything still R2025a-shaped (CI runs this).
python scripts/webots_content_upgrade.py --check webots_world/worlds/*.wbt \
    webots_world/worlds/.*.wbproj webots_world/protos/*.proto

# Print the light mapping.
python scripts/webots_content_upgrade.py --mapping
```

The tool converts a `Transform` only where R2025a converted it at load time,
and only in files whose header is older than R2025b. Running it twice changes
nothing. Generators import `WORLD_HEADER`, `UPSTREAM_ASSETS`,
`light_intensity` and `background_luminosity` from it, so generated content
and converted content agree. Each regenerated file was checked to be
byte-identical to the tool's conversion of its R2025a output.

## Found while converting

- **The zebrafish world never loaded.** Its water `ContactProperties` gave
  `coulombFriction 0.05 0.05 0.05` without brackets, which is a syntax error
  for an MFFloat field. Webots R2025a and R2027a both refused the file. The
  generator (`sim_content.py`) now writes `coulombFriction 0.05`, which is the
  same symmetric friction.
- **The shared world's mass ratio.** Webots warns that the ratio between the
  1.2 kg hexapod and the 1e-05 kg zebrafish jaw solid is a source of physics
  instability. The conversion changes no mass. The warning is accepted in
  `scripts/qa/world_load_known_warnings.txt` until the owner decides on the
  fish's smallest masses.
- **Habitats.** The `NmHabitat*` PROTOs place their Solids inside a
  `Transform` that carries a PROTO `scale`. In R2027a, Webots keeps every one
  of them, with no warning. The world-load report counts the kept children:
  Terrain 106, Orchard 118, Room 89 and Stream 146, the same as the PROTOs
  define.

## Checks

- `scripts/qa/check_worlds_load.py` loads every world headless in the CI
  Webots build. It sets the robot controllers to `<none>`, so the check covers
  parsing, PROTO expansion and node validation. It fails on any warning or
  error that is not listed as known, and reports how many children each
  habitat instance keeps.
- `scripts/webots_content_upgrade.py --check` (see above).
- `scripts/check_shared_world_contract.py` checks the NAO+ bodies, which must
  derive from the R2027a `Nao` `EXTERNPROTO`.
- `make test-policy` in `nm_ecology_supervisor` covers the light mapping in
  `light_response.hpp`.
