# Micromouse — firmware ESP32

Firmware para um robô diferencial Micromouse, com controle de locomoção, leitura de encoders, sensores infravermelhos, representação do labirinto e planejamento por Flood Fill.

## Hardware

- **Microcontrolador:** ESP32 Dev Module (módulo ESP-WROOM-32).
- **Ponte H:** DRV8833, com entradas PWM independentes.
- **Motores:** dois motores DC com redução e discos encoders de canal único.
- **Sensores:** quatro canais infravermelhos analógicos (esquerda, direita e dois frontais).
- **Alimentação:** quatro pilhas AA recarregáveis; conferir níveis de tensão e ligação do terra comum.

| Conexão | GPIO |
| --- | ---: |
| Motor esquerdo: IN1 / IN2 | 16 / 17 |
| Motor direito: IN3 / IN4 | 19 / 18 |
| DRV8833: EEP/nSLEEP, quando aplicável | 25 |
| Encoder esquerdo / direito | 34 / 35 |
| IR esquerdo / direito | 33 / 32 |
| IR frontal esquerdo / direito | 39 / 36 |

**Atenção:** o tratamento de `EEP/nSLEEP` depende do módulo DRV8833 utilizado. Se o próprio módulo já mantiver essa entrada em nível alto, não ligue GPIO25 em paralelo a essa alimentação. Evite aplicar tensões acima dos limites das entradas ADC do ESP32. Verifique os níveis elétricos dos sensores e alimentação antes de ligar.

## Estrutura

```text
Micromouse/
├── README.md
├── .gitignore
└── Micromouse/
    ├── Micromouse.ino
    ├── MazeNav.h
    ├── PoseControl.h
    ├── Calibration.h
    └── Calibration.example.h
```

- `Micromouse.ino`: integração do ESP32, motores, sensores e fluxo da navegação; inclui comandos Bluetooth de diagnóstico.
- `MazeNav.h`: representação de paredes e custo de células com Flood Fill.
- `PoseControl.h`: modelo diferencial e geração de referências de velocidade em cascata.
- `Calibration.h`: carrega a calibração local, quando disponível.
- `Calibration.example.h`: valores **não calibrados**, usados apenas como modelo compilável.

## Calibração privada

**Os parâmetros experimentais do protótipo não acompanham a versão pública.** A configuração de exemplo possui ganhos e acionamentos zerados de propósito, para não representar valores de ensaios como configurações universais. **Não é uma configuração pronta para dirigir o robô.**

Para utilizar fisicamente o firmware, copie `Micromouse/Calibration.example.h` para `Micromouse/Calibration.local.h` e ajuste as variáveis conforme os ensaios do seu equipamento. O arquivo local é ignorado pelo Git. Os parâmetros incluem: ciclo mínimo e máximo de trabalho, referências por roda, ganhos dos controladores, escala dos encoders, limiares IR, correção de partida e curva segmentada.

As constantes de geometria nominal e os pinos permanecem visíveis no projeto, porque são necessários para documentar o hardware. Parâmetros enviados pelo Bluetooth durante a execução não são automaticamente persistidos na memória após reinicialização.

## Compilação

1. Instale o Arduino IDE e o core **Arduino-ESP32 3.x**.
2. Abra `Micromouse/Micromouse.ino` e selecione a placa **ESP32 Dev Module**.
3. Prepare `Calibration.local.h` antes de utilizar motores ou navegação física.
4. Compile e grave; confirme a pinagem e a alimentação antes dos primeiros testes.
5. Teste separadamente encoders, IR e motores com rodas suspensas antes de iniciar movimentos no chão.