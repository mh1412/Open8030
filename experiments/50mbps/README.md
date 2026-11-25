# 50 Mbps exploration

`radio-candidate.patch` preserves experimental directional SDIO buffer sizes,
larger receive allocation, scoped high-rate MCS hysteresis, and diagnostic
commands including the synthetic receive generator. No blobs or captures are
included. The normal build does not apply this patch.

Apply with `git apply experiments/50mbps/radio-candidate.patch` in an isolated
checkout of this branch. Use the existing board profile and transport/role
selection. The receiver experiment also sets CMAKE_C_FLAGS=-DAR_NO_CEILING_40
in the runtime build; do not drop other required compiler flags. Its changed
MCS hysteresis is restricted to 40 MHz short-frame mode. The air build keeps
its normal AR_ROLE_AP selection and uses the larger host-input capacity.

Use matching Kestrel/ar_libre exploration patches. Host transfers are 16 KiB;
this does not alter the over-the-air packet format. Capability negotiation
and legacy fallback are not implemented. Do not enable the synthetic generator
while expecting normal video delivery. These diagnostic commands and relaxed
rate thresholds require further integration before production use.

Normal calibration remains per-device. No universal transmit-power or
field-range improvement is claimed by this experiment.
