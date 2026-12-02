# Teknik Dokümantasyon (`docs/`)

Bu dizin; iki tekerlekli denge robotunun donanım ölçümlerini, kontrol/optimizasyon kılavuzlarını, CAD kesim şablonlarını, teknik SVG şemalarını ve resmi şartname/rapor belgelerini içerir.

## Dizin İçeriği

- [hardware_measurements.md](hardware_measurements.md): Gerçek donanım masaüstü ölçüm ve montaj kaydı (`DEADBAND_VOLTS`, `KE_MOTOR`, `R_ARMATURE`, dişli boşluğu, enkoder PPR).
- [pid_optimization.md](pid_optimization.md): 2 aşamalı Webots Optuna boru hattı ve aktif SSOT kontrol/füzyon/homing kazanç özeti.
- [voltage_model.md](voltage_model.md): JGB37-520 DC motor, TB6612FNG gerilim/PWM modeli ve sürtünme varsayımları.
- `assets/`: İngilizce vektörel sistem mimarisi (`self_balancing_robot_architecture.svg`) ve durum akış diyagramı (`self_balancing_robot_flowchart.svg`).
- `cad/`: 4 katmanlı 5 mm Dekota şasi çizim üreteçleri ([README.md](cad/README.md), `generate_chassis.py`, `generate_printable_pdf.py`), DXF, SVG ve 1:1 A4 PDF kesim şablonları.
- `reports/`: Resmi FR-1558 proje yönetim planı PDF'i.
- `specs/`: YTÜ EEF ÇDTP resmi şartname, tanıtım ve takvim belgeleri.
