KICAD_CLI ?= kicad-cli
PYTHON ?= python3

PCB := hardware/kicad/esphome-chilipad.kicad_pcb
CRICUT_SVG := hardware/chilipad-cardstock-fit.svg
PCBWAY_ZIP := hardware/esphome-chilipad-pcbway.zip
GERBER_LAYERS := F.Cu,B.Cu,F.Mask,B.Mask,F.Silkscreen,B.Silkscreen,F.Paste,B.Paste,Edge.Cuts

.PHONY: all cricut gerbers clean
all: cricut gerbers

cricut:
	$(PYTHON) hardware/export-cricut.py "$(KICAD_CLI)" "$(PCB)" "$(CRICUT_SVG)"

gerbers:
	@set -eu; \
	work=$$(mktemp -d hardware/.pcbway.XXXXXX); \
	trap 'rm -rf "$$work"' EXIT; \
	$(KICAD_CLI) pcb export gerbers --layers "$(GERBER_LAYERS)" \
		--no-x2 --subtract-soldermask --check-zones --output "$$work/" "$(PCB)"; \
	$(KICAD_CLI) pcb export drill --format excellon --drill-origin absolute \
		--excellon-separate-th --output "$$work/" "$(PCB)"; \
	(cd "$$work" && $(PYTHON) -m zipfile -c pcbway.zip *); \
	mv "$$work/pcbway.zip" "$(PCBWAY_ZIP)"; \
	printf 'Created %s\n' "$(PCBWAY_ZIP)"

clean:
	rm -f -- "$(CRICUT_SVG)" "$(PCBWAY_ZIP)"
