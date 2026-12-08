# tl_pn532

Near Field Communication (NFC) controller Zephyr OS driver.
Implements passive tag emulator mode with ISO/IEC 7816-4 APDU exchange.

## Driver details

This driver is compatible with [`PN532`](https://www.nxp.com/docs/en/nxp/data-sheets/PN532_C1.pdf).

For evaluation the next module could be used [`PN532 NFC RFID Module`](https://www.elechouse.com/elechouse/images/product/PN532_module_V3/PN532_%20Manual_V3.pdf).

The driver implements I<sup>2</sup>C connection mode:

When use evaluation module select I<sup>2</sup>C interface by onboard DIP switch:

| working interface | channel 1 | channel 2 |
|-------------------|-----------|-----------|
| I<sup>2</sup>C    | ON        | OFF       |

SoC connection:

| PN532 pin name | pin usage                      | .dts property, "pn532"   | SOC pin                       |
|----------------|--------------------------------|--------------------------|-------------------------------|
| GND            | Ground                         |                          | GND                           |
| VCC            | Power supply, 3.3V             | i2c-bus                  | +3.3V                         |
| SCL            | I<sup>2</sup>C clocks          | i2c-bus, pinctrl i2c_scl | I<sup>2</sup>C clock, pull-up |
| SDA            | I<sup>2</sup>C data            | i2c-bus, pinctrl i2c_sda | I<sup>2</sup>C data, pull-up  |
| IRQ            | PN532 interrupt request output | isr-port, isr-port-pin   | GPIO input, pull-up, ISR      |
| RSTO           | PN532 reset input              | rst-port, rst-port-pin   | GPIO output                   |

.dts node example:

```bash
pn532_matter: pn532 {
	compatible = "pn532";
	i2c-bus = <&i2c>;
	isr-port = <&gpioe>;
	isr-port-pin = <5>;
	rst-port = <&gpioe>;
	rst-port-pin = <4>;
};
```

Module is enabled by _CONFIG_PN532=y_

## Related repositories

| Repository                                                          | Role                                        |
|---------------------------------------------------------------------|---------------------------------------------|
| [`telink-semi/tl_zephyr`](https://github.com/telink-semi/tl_zephyr) | Telink Zephyr SDK — west top-level manifest |
