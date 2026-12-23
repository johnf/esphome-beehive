# Datasheets

The manufacturer's datasheet for each part the ADRs name, kept here so the schematic can be drawn
and checked offline. Download a newer revision when one appears, and replace the file.

| File | Part | Used for | Source | Revision |
|---|---|---|---|---|
| [esp32-s3-wroom-1.pdf](esp32-s3-wroom-1.pdf) | ESP32-S3-WROOM-1 (C2913204) | module, ADR 0008 | [Espressif](https://www.espressif.com/sites/default/files/documentation/esp32-s3-wroom-1_wroom-1u_datasheet_en.pdf) | v1.8 |
| [esp32-s3.pdf](esp32-s3.pdf) | ESP32-S3 | the module's chip: pins, strapping, PDM | [Espressif](https://www.espressif.com/sites/default/files/documentation/esp32-s3_datasheet_en.pdf) | v2.2 |
| [bq25185.pdf](bq25185.pdf) | TI BQ25185 (C19725033) | charger, ADR 0003 | [TI](https://www.ti.com/lit/ds/symlink/bq25185.pdf) | SLUSF65B, August 2026 |
| [tps63802.pdf](tps63802.pdf) | TI TPS63802 (C2845237) | 3.3 V buck-boost, ADR 0008 | [TI](https://www.ti.com/lit/ds/symlink/tps63802.pdf) | SLVSEU9D |
| [wpn-series.pdf](wpn-series.pdf) | Sunlord WPN252012ER47MT (C317620) | buck-boost inductor, ADR 0008 | [mirror](https://static.chipdip.ru/lib/660/DOC012660034.pdf) | WPN series, July 2016; LCSC's copy wouldn't download |
| [ina226.pdf](ina226.pdf) | TI INA226 (C49851) | solar and load monitors, ADR 0003 | [TI](https://www.ti.com/lit/ds/symlink/ina226.pdf) | SBOS547C, August 2026 |
| [max17260.pdf](max17260.pdf) | ADI MAX17260 (C350946) | fuel gauge, ADR 0015 | LCSC copy; analog.com refused | Rev 1 |
| [90-0063.pdf](90-0063.pdf) | Maxim land pattern 90-0063 | the MAX17260's footprint, which matches it: pads 0.075 mm longer, all else within 0.03 mm | [Internet Archive copy](https://web.archive.org/web/20261106134108/https://www.analog.com/media/en/package-pcb-resources/land-pattern/tdfn/90-0063.pdf); analog.com didn't answer | F |
| [hy2112.pdf](hy2112.pdf) | HYCON HY2112-CB (C168764) | battery protection, ADR 0015 | [mirror](https://elektrotanya.com/sites/default/files/comment/2020/06/hy2112_hycon.pdf) | DS-HY2112-V08 |
| [fs8205a.pdf](fs8205a.pdf) | TECH PUBLIC FS8205A (C2830320) | protection MOSFETs, ADR 0015 | LCSC | |
| [ao3400a.pdf](ao3400a.pdf) | AOS AO3400A (C20917) | battery reverse polarity, ADR 0015 | [AOS](https://www.aosmd.com/res/datasheets/AO3400A.pdf) | Rev 3.1 |
| [ao3401a.pdf](ao3401a.pdf) | AOS AO3401A (C15127) | solar reverse polarity, sensor supply switch | [AOS](https://www.aosmd.com/res/datasheets/AO3401A.pdf) | Rev 3.1 |
| [smaj10ca.pdf](smaj10ca.pdf) | SMAJ10CA | solar TVS, ADR 0003 | [ST](https://www.st.com/resource/en/datasheet/smaj10ca.pdf) | ST's version; the board's part, C315986, is Littelfuse's |
| [srv05-4.pdf](srv05-4.pdf) | TECH PUBLIC SRV05-4 (C558418) | ESD arrays on the hive cable and USB, ADRs 0008, 0012 | LCSC | |
| [tpd4e1u06.pdf](tpd4e1u06.pdf) | TI TPD4E1U06 (C124691) | ESD arrays on the load cell cable, ADR 0011 | [TI](https://www.ti.com/lit/ds/symlink/tpd4e1u06.pdf) | SLVSBQ9E, October 2026 |
| [nau7802.pdf](nau7802.pdf) | Nuvoton NAU7802SGI (C2614351) | load cell ADC, ADR 0011 | [Nuvoton](https://www.nuvoton.com/export/resource-files/en-us--DS_NAU7802_DataSheet_EN_Rev2.6.pdf) | Rev 2.6, December 2023 |
| [sht4x.pdf](sht4x.pdf) | Sensirion SHT40-AD1F (C7461846) | hive and box humidity, ADRs 0005, 0008 | [Sensirion](https://sensirion.com/resource/datasheet/sht4x) | v7.3, June 2026 |
| [im73d122.pdf](im73d122.pdf) | Infineon IM73D122 (C5563886) | PDM microphone, ADRs 0005, 0012 | [mirror](https://static.chipdip.ru/lib/911/DOC028911535.pdf) | v1.0 |
| [sn74lvc1g17.pdf](sn74lvc1g17.pdf) | TI SN74LVC1G17 (C10425) | unfitted buffer on the microphone's data line, ADR 0012 | [TI](https://www.ti.com/lit/ds/symlink/sn74lvc1g17.pdf) | SCES351Y, October 2025 |
| [ds18b20.pdf](ds18b20.pdf) | DS18B20 | temperature probes, ADR 0010 | [SparkFun mirror](https://cdn.sparkfun.com/datasheets/Sensors/Temp/DS18B20.pdf) | an old preliminary copy; analog.com refused |
| [mf52a103f3950.pdf](mf52a103f3950.pdf) | MF52A103F3950 (C13879) | battery thermistor beads, ADR 0015 | LCSC | |
| [db2erc-3.5.pdf](db2erc-3.5.pdf) | DORABO DB2ERC-3.5 (4-way C395831, 8-way C395842) | 3.5 mm pluggable terminal headers, ADR 0004 | LCSC | TO-1, November 2022 |
| [db2erc-5.08.pdf](db2erc-5.08.pdf) | DORABO DB2ERC-5.08 (2-way C395737) | battery terminal header, ADR 0004 | LCSC | M1, June 2025 |
| [db2erc-7.62.pdf](db2erc-7.62.pdf) | DORABO DB2ERC-7.62 (2-way C395891) | solar terminal header, ADR 0004 | LCSC | TO-1, November 2022 |
| [db2ek-3.5.pdf](db2ek-3.5.pdf) | DORABO DB2EK-3.5 (4-way C395832, 8-way C395844) | plugs for the 3.5 mm headers, ADR 0004 | LCSC | TO-1, November 2022 |
| [db2ek-5.08.pdf](db2ek-5.08.pdf) | DORABO DB2EK-5.08 (2-way C395732) | battery plug, ADR 0004 | LCSC | TO-1, November 2022 |
| [db2ek-7.62.pdf](db2ek-7.62.pdf) | DORABO DB2EK-7.62 (2-way C395887) | solar plug, ADR 0004 | LCSC | TO-1, November 2022 |
| [type-c-16pin-2md-073.pdf](type-c-16pin-2md-073.pdf) | SHOU HAN TYPE-C 16PIN 2MD(073) (C2765186) | USB-C socket, ADR 0008 | LCSC | |
| [ts-1187a.pdf](ts-1187a.pdf) | XKB TS-1187A-B-A-B (C318884) | BOOT and RESET buttons, ADR 0008 | LCSC | |

Not here: the Gore GAW334 acoustic vent (ADR 0005), because gore.com
refused the download.
