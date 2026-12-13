from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
MAIN = ROOT / "core1_cyt4bb7/project/user/main_cm7_0.c"
ISR = ROOT / "core1_cyt4bb7/project/user/cm7_0_isr.c"
GATEWAY = ROOT / "core1_cyt4bb7/project/code/comm/paramSyncGateway.c"


main_text = MAIN.read_text(encoding="utf-8")
assert main_text.index("debug_init();") < main_text.index("processInit();"), (
    "Core1 UART owner must initialize before parameter gateway")

isr_text = ISR.read_text(encoding="utf-8")
uart0_isr = isr_text[isr_text.index("void uart0_isr") :]
assert uart0_isr.index("uart_isr_mask(UART_0)") < uart0_isr.index(
    "paramSyncGatewayRxIrqHandler()"), (
    "UART0 driver ISR mask must stage bytes before gateway drain")

gateway_text = GATEWAY.read_text(encoding="utf-8")
handler = gateway_text[
    gateway_text.index("void paramSyncGatewayRxIrqHandler") :
    gateway_text.index("void paramSyncGatewayPoll")
]
assert "uart_query_buffer(UART_0" in handler
assert "uart_query_byte(UART_0" not in handler
assert "uart_rx_interrupt(" not in gateway_text
assert "paramSyncGatewayDecode" not in handler
assert "uart_write" not in handler

print("Core1 parameter gateway UART ownership static checks passed")
