# QcomDsiDcsDisplay

SM8550 DPU 9.0 + DSI0 CMD-mode MIPI DCS display driver for the Samsung E6 AMOLED panel (`1080x2400`, locked 120 Hz, zero ProMotion/VRR fallback).

## Modules

- `include/QcomDsiCmdDma.h`, `src/QcomDsiCmdDma.c`: SM8550 DSI0 (`0x0ae94000`) HS/LP command-mode DCS packet TX engine with 16 KiB page-safe MMIO alignment and CMD-mode scanout serialization.
- `include/QcomSamsungE6Panel.h`, `src/QcomSamsungE6Panel.c`: Locked 120 Hz HS-mode DCS sequence + TE ON (`35 00`), perceptual MIPI DCS `0x51` backlight curve, and standby sleep/wake with unconditional 120 Hz restore.
- `include/QcomDpu9CmdVblank.h`, `src/QcomDpu9CmdVblank.c`: SM8550 DPU 9.0 `INTF_1` CMD-mode 120 Hz hardware TE VBlank IRQ handler (GIC SPI 83, `dpu-vblank=1`).
- `include/QcomDpu9FuxiScanout.h`, `src/QcomDpu9FuxiScanout.cpp`: Single-link CMD-mode DPU 9.0 backend with UBWC 4.0/4.2 (`dpu-ubwc=2`), VIG0 QSEED4 (`1206x2622 -> 1080x2400`), and `CTL_0` fast-flip.
- `include/QcomDsiBacklight.h`, `src/QcomDsiBacklight.cpp`: `AppleARMBacklight` publisher backed by `QcomSamsungE6Panel`.

## Host Tests

```sh
clang -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined -Iinclude \
  -c src/QcomDsiCmdDma.c -o /tmp/qcom_dsi_cmd_dma.o && \
clang -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined -Iinclude \
  -c src/QcomSamsungE6Panel.c -o /tmp/qcom_e6_panel.o && \
clang -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined -Iinclude \
  -c src/QcomDpu9CmdVblank.c -o /tmp/qcom_dpu9_vb.o && \
clang++ -std=c++17 -Wall -Wextra -Werror -fsanitize=address,undefined -Iinclude \
  -c src/QcomDsiBacklight.cpp -o /tmp/qcom_dsi_bl.o && \
clang -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined -Iinclude \
  -c tests/test_dsi_dcs_120hz.c -o /tmp/test_dsi_dcs_120hz.o && \
clang++ -fsanitize=address,undefined /tmp/qcom_dsi_cmd_dma.o /tmp/qcom_e6_panel.o \
  /tmp/qcom_dpu9_vb.o /tmp/qcom_dsi_bl.o /tmp/test_dsi_dcs_120hz.o -o /tmp/test_dsi_dcs_120hz && \
/tmp/test_dsi_dcs_120hz
```
