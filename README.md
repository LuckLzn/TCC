# Torrador de café de bancada com controle multissensorial

Software do TCC **"Desenvolvimento de um torrador de café de bancada com controle de perfil em
malha fechada baseado em análise multissensorial"**. Autores: Lucas Zarutzki Nunes e João Octavio
Mazon. Orientador: Prof. Dr. Carlos Raimundo Erig Lima. Engenharia Mecatrônica, UTFPR, 2026.

O torrador de leito fluidizado (30 g) segue um perfil de temperatura com PID + feedforward e reage
ao próprio café: **ouve o first crack** (microfone + FFT) e **enxerga a cor** dos grãos (câmera,
HSV/CIELAB) para decidir a fase de desenvolvimento e o ponto de corte (DTR, L\* ou BT máxima).

```
 termopar K ─ MAX6675 ─┐                            ┌─ dimmer TRIAC ─ resistência
 microfone ─ ADC1/I2S ─┤  ESP32 DevKit v1           ├─ TIL111 + IRLZ44N ─ soprador 20 V
 ESP32-CAM (OV3660) ───┤  Core 1: PID + FSM + USB   ├─ USB ─ Artisan / logger / monitor Python
   (H,S,V,L*,a*,b*)    │  Core 0: FFT + UART câmera │
```

## Conteúdo

| Pasta | O que tem |
|---|---|
| [`firmware/`](firmware) | PlatformIO: `controller` (ESP32 DevKit), `camera` (ESP32-CAM, OV3660) e testes `native` |
| [`firmware/lib/roaster_core`](firmware/lib/roaster_core/src) | lógica independente de hardware: PID, RoR, filtro da BT, perfis, FSM, detector de crack, cor, protocolos, segurança |
| [`profiles/`](profiles) | perfis HTST, MTMT e LTLT (JSON → `tools/gen_profiles.py` → `default_profiles.h`) |
| [`tools/`](tools) | Python: logger serial, monitor gráfico (Tk), identificação FOPDT, sintonia, simulação, métricas e estatística |
| [`matlab/`](matlab) | identificação e sintonia em MATLAB/Octave |
| [`docs/`](docs) | [hardware e ligações](docs/hardware.md), [arquitetura](docs/arquitetura.md), [procedimentos das Fases 1–4](docs/procedimentos.md), [rastreabilidade dos requisitos](docs/rastreabilidade.md) |

## Início rápido

```bash
# testes no PC (lógica + simulação em malha fechada)
cd firmware && pio test -e native

# gravar
pio run -e controller -t upload     # ESP32 DevKit
pio run -e camera -t upload         # ESP32-CAM (desconecte a UART do DevKit e ponha GPIO0 em GND)

# ferramentas (na raiz do repositório)
pip install -r tools/requirements.txt
python -m pytest tools/tests
python tools/serial_logger.py --port /dev/ttyUSB0 --start MTMT --label lote1   # CSV pela linha de comando
python tools/monitor.py                                                         # supervisório gráfico + CSV
```

Comandos principais pela serial (115200): `START;MTMT` → `CHARGE` (grãos na câmara) → a torra segue
sozinha até `DONE`. Também há `DROP`, `ABORT`, `RESET`, `STATUS` e `HELP`. O botão BOOT da placa faz o
mesmo: toque curto avança, toque longo (> 2 s) aborta. Lista completa em
[docs/arquitetura.md](docs/arquitetura.md#protocolos).

> **Perfis:** depois de editar qualquer `profiles/*.json`, rode `python tools/gen_profiles.py`.
> O firmware usa o header gerado, não o JSON; o teste `pytest` acusa header desatualizado.

## Fluxo de trabalho do TCC 2

1. **Fase 1**: ensaio ao degrau → `identify_fopdt.py` → `MODEL;...` → `tune_pid.py` → `GAINS;...` → `SAVE`.
2. **Fase 2**: ajuste do PID, ROI/exposição da câmera (interface web) e limiar do detector de crack.
3. **Fase 3**: torras completas, Artisan, testes das proteções.
4. **Fase 4**: 5 lotes × 3 perfis → `analyze_roast.py` e `batch_stats.py` (IAE, μ/σ/CV, acerto do FC, DTR).

Passo a passo em [docs/procedimentos.md](docs/procedimentos.md).

## Estado da verificação

- Lógica do firmware (`roaster_core`): **63 testes Unity** em 8 suítes, entre eles uma simulação em
  malha fechada dos três perfis (erro médio de rastreamento de 0,1 a 0,5 °C com o modelo de referência
  K = 2,6 °C/%, τ = 90 s, θ = 8 s, dentro do RNF-01) e os cortes por DTR, L\*, matiz e BT máxima.
- Ferramentas Python: 20 testes pytest (incluindo a checagem de que `default_profiles.h` está em dia
  com os JSON). Os scripts MATLAB rodam no GNU Octave e dão os mesmos parâmetros do Python.
- Firmwares do ESP32 (`controller` e `camera`): escritos contra o Arduino-ESP32 2.0.17
  (`espressif32@6.9.0`) e em uso nos ensaios de bancada. Antes de ligar a resistência depois de
  qualquer mudança, rode `pio run` e os passos de verificação de `docs/procedimentos.md`.
- Ganhos e modelo padrão já vêm da identificação da Fase 1 (K = 2,89 °C/%, τ = 78,9 s, θ = 5,1 s);
  os perfis continuam sendo **valores de partida** a conferir com Debona (2021).
