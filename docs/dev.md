# Developer notes

## OpenRocket cross-check

Cross-check against OpenRocket 24.12 (needs Java 17+; not part of the regular test run):
`acs5_aero.ork.write_ork` writes the rocket as an `.ork` file, and the `openrocket`
tests compare launch mass and CG, CNα and CP at Mach 0.3, drag coefficients and
the simulated burnout speed and apogee with this model. The jar is read from
`ACS5_OPENROCKET_JAR`, by default `~/.cache/acs5/OpenRocket-24.12.jar`
(release asset of [openrocket/openrocket](https://github.com/openrocket/openrocket/releases/tag/release-24.12)):

```bash
mkdir -p ~/.cache/acs5
curl -L -o ~/.cache/acs5/OpenRocket-24.12.jar \
  https://github.com/openrocket/openrocket/releases/download/release-24.12/OpenRocket-24.12.jar
uv run --directory tools/aero --group openrocket pytest -m openrocket
```

Without the jar these tests are skipped.

## Changing the CubeMX configuration

Peripheral setup lives in `ACS5.ioc`. Edit it in STM32CubeMX and regenerate;
project code inside generated files sits in `USER CODE` blocks, which CubeMX
keeps. Headless regeneration:

```bash
printf 'config load %s\nproject generate\nexit\n' "$PWD/ACS5.ioc" > gen.txt
~/STM32CubeMX/STM32CubeMX -q gen.txt
```

Check `git diff` afterwards: CubeMX may rewrite the linker script with CRLF line
endings; the project's copy carries the `.dma_buf` and `.noinit` sections.
