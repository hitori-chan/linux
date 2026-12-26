# SPDX-License-Identifier: GPL-2.0

obj-$(CONFIG_DRM_ASAHI) += asahi.o

# The driver's crate is edition 2024; the kernel's crates stay at 2021.
RUSTFLAGS_REMOVE_asahi.o := --edition=2021
RUSTFLAGS_asahi.o := --edition=2024

# The fuzzer's coverage (CONFIG_KCOV without INSTRUMENT_ALL): this driver's alone.
KCOV_INSTRUMENT := y
