# SPDX-License-Identifier: GPL-2.0-only
# TB-8703N Linux 6.12 / Android 16
SHELL := /bin/bash
.DEFAULT_GOAL := verify
recipe := $(CURDIR)/m248
base := tb8703n-m246-camera64c-boot.img
LOS ?= $(CURDIR)/../../../los23
export KERNEL_OUTPUT OUTPUT

.PHONY: verify boot
verify boot:
	@set -euo pipefail; \
	if [[ "$@" == boot ]]; then \
		: "$${OUTPUT:?set OUTPUT to a new boot image path}"; \
		[[ ! -e "$$OUTPUT" && ! -L "$$OUTPUT" ]] || { echo 'Output exists' >&2; exit 1; }; \
	fi; \
	tmp=$$(mktemp -d); \
	trap 'rm -rf -- "$$tmp"' EXIT; \
	sha256sum -c --ignore-missing m246/boot.sha256; \
	(cd "$(recipe)/artifacts" && sha256sum -c ../artifacts.sha256); \
	if [[ -z "$$KERNEL_OUTPUT" ]]; then \
		KERNEL_OUTPUT="$$tmp/kernel"; \
		"$(recipe)/build-kernel.sh" "$$KERNEL_OUTPUT"; \
	fi; \
	bootdir="$$KERNEL_OUTPUT/arch/arm64/boot"; \
	mkdir "$$tmp/artifacts"; \
	cp "$(recipe)/artifacts/"*.so "$(recipe)/artifacts/"*.ko \
		"$$bootdir/Image.gz" "$$bootdir/dts/qcom/msm8953-lenovo-tb8703n.dtb" "$$tmp/artifacts/"; \
	if [[ "$@" == verify ]]; then \
		(cd "$$tmp/artifacts" && sha256sum -c "$(recipe)/artifacts.sha256"); \
	fi; \
	python3 -I "$(recipe)/pack_m248.py" "$(base)" "$$tmp/artifacts" "$$tmp/boot.img"; \
	python3 -I "$(recipe)/preflight_continuous.py" "$(LOS)/autodev_stack/eval/preflight_boot_gates.py" "$$tmp/boot.img"; \
	if [[ "$@" == verify ]]; then \
		(cd "$$tmp" && sha256sum -c "$(recipe)/boot.sha256"); \
	else \
		(set -o noclobber; cat "$$tmp/boot.img" > "$$OUTPUT"); \
	fi
