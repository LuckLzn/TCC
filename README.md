# Torrador de café de bancada com controle multissensorial

Software do TCC **"Desenvolvimento de um torrador de café de bancada com controle de perfil em
malha fechada baseado em análise multissensorial"**. Autores: Lucas Zarutzki Nunes e João Octavio
Mazon. Orientador: Prof. Dr. Carlos Raimundo Erig Lima. Engenharia Mecatrônica, UTFPR, 2026.

O torrador de leito fluidizado (50 g) segue um perfil de temperatura com PID e reage ao próprio
café: **ouve o first crack** (microfone + FFT) e **enxerga a cor** dos grãos (câmera, HSV/LAB)
para decidir a fase de desenvolvimento e o ponto de corte.

```
 termopar K ─ MAX6675 ─┐                       ┌─ dimmer TRIAC ─ resistência
 microfone ─ ADC/I2S ──┤  ESP32 DevKit         ├─ ponte H ─ soprador 12 V
 ESP32-S + OV3660 ─────┤  Core 1: PID + FSM    ├─ USB ─ Artisan / logger Python
    (cor HSV/LAB, UART)│  Core 0: FFT          │
```

## Conteúdo

| Pasta | O que tem |
|---|---|
| [`firmware/`](firmware) | PlatformIO: `controller` (ESP32 DevKit), `camera` (ESP32-S + OV3660) e testes `native` |
| [`firmware/lib/roaster_core`](firmware/lib/roaster_core/src) | lógica independente de hardware: PID, RoR, perfis, FSM, detector de crack, cor, protocolos, segurança |
| [`profiles/`](profiles) | perfis HTST, MTMT e LTLT (JSON → `tools/gen_profiles.py` → header C++) |
| [`tools/`](tools) | Python: logger serial, identificação FOPDT, sintonia, simulação, métricas e estatística |
| [`matlab/`](matlab) | identificação e sintonia em MATLAB/Octave |
| [`docs/`](docs) | [hardware e ligações](docs/hardware.md), [arquitetura](docs/arquitetura.md), [procedimentos das Fases 1–4](docs/procedimentos.md), [rastreabilidade dos requisitos](docs/rastreabilidade.md) |

## Início rápido

```bash
# testes no PC (lógica + simulação em malha fechada)
cd firmware && pio test -e native

# gravar
pio run -e controller -t upload     # ESP32 DevKit
pio run -e camera -t upload         # ESP32-CAM (desconecte a UART do DevKit e ponha GPIO0 em GND)

# ferramentas
pip install -r tools/requirements.txt
python -m pytest tools/tests
python tools/serial_logger.py --port /dev/ttyUSB0 --start MTMT --label lote1
```

Comandos principais pela serial (115200): `START;MTMT` → `CHARGE` (grãos na câmara) → a torra segue
sozinha até `DONE`. Também há `DROP`, `ABORT`, `STATUS` e `HELP`. O botão BOOT da placa faz o mesmo:
toque curto avança, toque longo aborta. Lista completa em [docs/arquitetura.md](docs/arquitetura.md#protocolos).

## Fluxo de trabalho do TCC 2

1. **Fase 1**: ensaio ao degrau → `identify_fopdt.py` → `MODEL;...` → `tune_pid.py` → `GAINS;...` → `SAVE`.
2. **Fase 2**: ajuste de PID, ROI/exposição da câmera e limiar do detector de crack.
3. **Fase 3**: torras completas, Artisan, testes das proteções.
4. **Fase 4**: 5 lotes × 3 perfis → `analyze_roast.py` e `batch_stats.py` (IAE, μ/σ/CV, acerto do FC, DTR).

Passo a passo em [docs/procedimentos.md](docs/procedimentos.md).

## Estado da verificação

- Lógica do firmware (`roaster_core`): 51 testes Unity, entre eles uma simulação em malha fechada
  dos três perfis. Erro médio de rastreamento de 0,1 a 0,5 °C com o modelo de referência
  (K = 2,6 °C/%, τ = 90 s, θ = 8 s), dentro do RNF-01.
- Ferramentas Python: 17 testes pytest. Os scripts MATLAB rodam no GNU Octave e dão os mesmos
  parâmetros do Python.
- Firmwares do ESP32 (`controller` e `camera`): checados contra os headers do Arduino-ESP32 2.0.17,
  mas **ainda não compilados com o toolchain Xtensa nem testados no hardware**. Rodar
  `pio run` e seguir os passos de verificação de `docs/procedimentos.md` antes de ligar a resistência.
- Os perfis e os ganhos iniciais são **valores de partida**: perfis a conferir com Debona (2021),
  ganhos a substituir pelos da Fase 1.
