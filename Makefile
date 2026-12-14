# ReflexGuard build. Host targets need a C99 compiler (host-test: with ASan and UBSan) + Python 3.
# QNX targets need the QNX SDP 8.0 environment (source ~/qnx800/qnxsdp-env.sh).
CC      ?= cc
QCC     ?= qcc -Vgcc_ntox86_64
# -ffp-contract=off: no fused multiply-add, so the binaries compute exactly the C semantics
# that CBMC verified and that the Python twin reproduces bit for bit (finding F3,
# results/diff_fuzz_2026-11-30.txt: clang's default contraction flipped 1 decision per 1M).
CFLAGS  ?= -std=c99 -O2 -Wall -Wextra -ffp-contract=off
QFLAGS  ?= -O2 -Wall -ffp-contract=off -DRG_USE_SPEC -Igen
B       := build

.PHONY: all gen host-test host-smoke qnx clean
all: gen host-test

gen:
	python3 tools/rgen.py spec/amr-warehouse.yaml -o gen

$(B):
	mkdir -p $(B)

# host-test also builds $(B)/diff_cli, the harness of tools/diff_fuzz.py, without running it:
#   python3 tools/diff_fuzz.py --n 1000000 build/diff_cli
# and runs the invariant fuzzers of tests/fuzz/ briefly; longer: build/fuzz_gate 100000000 <seed>
FUZZ_SAN = -O1 -g -fsanitize=address,undefined -fno-sanitize-recover=all
host-test: gen | $(B)
	python3 tools/check_proof_pins.py
	python3 -m unittest discover -s tools/tests
	python3 -m unittest discover -s bridge/tests
	python3 -m unittest discover -s bridge/ai_planner/tests
	$(CC) $(CFLAGS) -DRG_USE_SPEC -Igen qnx/src/rg_monitor.c qnx/src/rg_spec_adapter.c qnx/tests/vectors_cli.c -o $(B)/vectors_cli -lm
	python3 tools/check_vectors.py $(B)/vectors_cli
	$(CC) $(CFLAGS) -DRG_USE_SPEC -Igen qnx/src/rg_monitor.c qnx/src/rg_spec_adapter.c qnx/tests/diff_cli.c -o $(B)/diff_cli -lm
	$(CC) $(CFLAGS) -DRG_USE_SPEC -Igen qnx/src/rg_monitor.c qnx/src/rg_spec_adapter.c qnx/tests/monitor_test.c -o $(B)/monitor_test -lm
	$(B)/monitor_test
	$(CC) $(CFLAGS) -O1 -g -fsanitize=address,undefined -fno-sanitize-recover=all qnx/src/rg_monitor.c qnx/tests/fuzz_decode.c -o $(B)/fuzz_decode -lm
	$(B)/fuzz_decode 1000000 1
	python3 tools/mutation_test.py
	$(CC) $(CFLAGS) qnx/src/rg_nms.c qnx/tests/nms_test.c -o $(B)/nms_test -lm
	$(B)/nms_test
	$(CC) $(CFLAGS) qnx/src/rg_auth.c qnx/tests/auth_test.c -o $(B)/auth_test
	$(B)/auth_test
	$(CC) $(CFLAGS) qnx/src/rg_auth.c qnx/src/rg_linkauth.c qnx/tests/linkauth_test.c -o $(B)/linkauth_test
	$(B)/linkauth_test
	$(CC) $(CFLAGS) -O1 -fsanitize=undefined -fno-sanitize-recover=all qnx/tests/freshness_test.c -o $(B)/freshness_test
	$(B)/freshness_test
	$(CC) $(CFLAGS) qnx/src/rg_monitor.c qnx/src/rg_advice.c qnx/tests/advice_test.c -o $(B)/advice_test -lm
	$(B)/advice_test
	$(CC) $(CFLAGS) qnx/src/rg_gate_core.c qnx/tests/gate_test.c -o $(B)/gate_test
	$(B)/gate_test
	$(CC) $(CFLAGS) $(FUZZ_SAN) qnx/src/rg_monitor.c tests/fuzz/fuzz_decide.c -o $(B)/fuzz_decide -lm
	$(B)/fuzz_decide 1000000 1
	$(CC) $(CFLAGS) $(FUZZ_SAN) qnx/src/rg_gate_core.c tests/fuzz/fuzz_gate.c -o $(B)/fuzz_gate -lm
	$(B)/fuzz_gate 300000 1
	$(CC) $(CFLAGS) $(FUZZ_SAN) qnx/src/rg_auth.c qnx/src/rg_linkauth.c tests/fuzz/fuzz_auth.c -o $(B)/fuzz_auth -lm
	$(B)/fuzz_auth 200000 1
	$(MAKE) --no-print-directory spec-check-all
	$(MAKE) --no-print-directory lib-check

qnx: gen | $(B)
	$(QCC) $(QFLAGS) qnx/src/rg_guardd.c qnx/src/rg_monitor.c qnx/src/rg_spec_adapter.c qnx/src/rg_privileges.c qnx/src/rg_auth.c qnx/src/rg_linkauth.c qnx/src/rg_gate_core.c -o $(B)/rg_guardd -lsocket -lm
	$(QCC) $(QFLAGS) qnx/src/rg_monitor.c qnx/src/rg_spec_adapter.c qnx/tests/vectors_cli.c -o $(B)/vectors_cli_qnx -lm
	$(QCC) -O2 -Wall qnx/tests/budget_spike.c -o $(B)/budget_spike
	$(QCC) -O2 -Wall -std=gnu99 -Iqnx/src qnx/src/rg_perceptd.c qnx/src/rg_nms.c qnx/src/rg_auth.c qnx/src/rg_linkauth.c -o $(B)/rg_perceptd -lm -lsocket
	$(QCC) $(QFLAGS) -std=gnu11 -Wextra -Iqnx/src qnx/src/rg_resmgr.c qnx/src/rg_monitor.c qnx/src/rg_spec_adapter.c qnx/tests/resmgr_selftest.c -o $(B)/resmgr_selftest -lm
	$(QCC) $(QFLAGS) -std=gnu11 -Wextra -Iqnx/src qnx/src/rg_gate.c qnx/src/rg_gate_core.c qnx/src/rg_privileges.c qnx/src/rg_auth.c qnx/src/rg_linkauth.c -o $(B)/rg_gate -lsocket
	$(QCC) $(QFLAGS) -std=gnu11 -Wextra -Iqnx/src qnx/tests/gate_probe.c qnx/src/rg_gate_core.c -o $(B)/gate_probe

# Host smoke test of the daemon, NOT part of host-test (it binds UDP 47800-47803 on this
# host): build rg_guardd for the host and drive it with tools/smoke_guardd.py over
# 127.0.0.1 (tools/host_smoke.sh; passes only on 'SMOKE 18/18 passed', its startup refusals
# and its timestamp phase), then run it with
# --gate <fifo> and check its RGC1 frame stream (tools/gate_host_smoke.py; passes only on
# 'GATE_HOST n/n PASS'), then check its opt-in security flags (tools/sec_host_smoke.py; passes
# only on 'SEC_SMOKE n/n PASS'). CI job 'host-smoke'.
host-smoke: gen | $(B)
	$(CC) -std=gnu11 -O2 -Wall -Wextra -ffp-contract=off -DRG_USE_SPEC -Igen qnx/src/rg_guardd.c qnx/src/rg_monitor.c qnx/src/rg_spec_adapter.c qnx/src/rg_privileges.c qnx/src/rg_auth.c qnx/src/rg_linkauth.c qnx/src/rg_gate_core.c -o $(B)/rg_guardd_host -lm -lpthread
	bash tools/host_smoke.sh $(B)/rg_guardd_host
	python3 tools/gate_host_smoke.py $(B)/rg_guardd_host
	python3 tools/sec_host_smoke.py $(B)/rg_guardd_host

# Safety-as-Code generality (docs/safety-as-code-examples.md): generate one spec into OUT,
# then run its vectors through the C monitor built against OUT and through the Python
# reference monitor (bridge/rg_bridge.reference_decide).
#   make spec-check SPEC=spec/hospital-amr.yaml OUT=gen-specs/hospital-amr
# SPEC may also come from the environment (SPEC=spec/cobot-cell.yaml make lib-example).
SPEC    ?= spec/amr-warehouse.yaml
OUT      = gen-specs/$(basename $(notdir $(SPEC)))

.PHONY: spec-check spec-check-all
spec-check: | $(B)
	python3 tools/rgen.py $(SPEC) -o $(OUT)
	$(CC) $(CFLAGS) -DRG_USE_SPEC -I$(OUT) qnx/src/rg_monitor.c qnx/src/rg_spec_adapter.c qnx/tests/vectors_cli.c -o $(B)/vectors_cli_$(notdir $(OUT)) -lm
	python3 tools/check_vectors.py --vectors $(OUT)/test_vectors.json $(B)/vectors_cli_$(notdir $(OUT))
	python3 tools/check_vectors.py --vectors $(OUT)/test_vectors.json --python $(SPEC)

# Explicit list of example specs (no glob): one line per spec.
spec-check-all:
	$(MAKE) --no-print-directory spec-check SPEC=spec/amr-warehouse.yaml OUT=gen-specs/amr-warehouse
	$(MAKE) --no-print-directory spec-check SPEC=spec/hospital-amr.yaml OUT=gen-specs/hospital-amr
	$(MAKE) --no-print-directory spec-check SPEC=spec/cobot-cell.yaml OUT=gen-specs/cobot-cell

# librg: the portable core of rg_guardd and rg_gate as one static library, build/librg.a, with its
# headers in build/include/ (include/reflexguard.h and the qnx/src headers it includes). No QNX
# headers; the decisions do no I/O and allocate nothing (reflexguard.h names the helpers that do);
# `make qnx` compiles the same sources into the daemons. The robot's limits come from SPEC: rgen.py
# writes its header to build/lib-spec/ (gen/ untouched). -ffp-contract=off is added after CFLAGS so
# that a CFLAGS taken from the environment cannot drop it (see CFLAGS above).
#   make lib-example                              # spec/amr-warehouse.yaml
#   make lib-example SPEC=spec/hospital-amr.yaml  # the same library code with another robot's limits
#   make lib-cxx-check                            # reflexguard.h from C++17 ($(CXX): g++, or c++ in Apple's make)
LIB_SRC := rg_monitor rg_spec_adapter rg_gate_core rg_auth rg_linkauth rg_advice rg_nms
LIB_HDR := rg_monitor.h rg_gate_core.h rg_auth.h rg_linkauth.h rg_freshness.h rg_advice.h rg_nms.h
CXXFLAGS ?= -std=c++17 -O2 -Wall -Wextra -pedantic

.PHONY: lib lib-example lib-cxx-check lib-check
lib: | $(B)
	rm -rf $(B)/lib-spec $(B)/lib-obj $(B)/include $(B)/librg.a
	mkdir -p $(B)/lib-obj $(B)/include
	python3 tools/rgen.py $(SPEC) -o $(B)/lib-spec > /dev/null
	for f in $(LIB_SRC); do $(CC) $(CFLAGS) -ffp-contract=off -DRG_USE_SPEC -I$(B)/lib-spec -c qnx/src/$$f.c -o $(B)/lib-obj/$$f.o || exit 1; done
	ar rcs $(B)/librg.a $(addprefix $(B)/lib-obj/,$(addsuffix .o,$(LIB_SRC)))
	cp include/reflexguard.h $(addprefix qnx/src/,$(LIB_HDR)) $(B)/include/

lib-example: lib
	$(CC) $(CFLAGS) -I$(B)/include examples/librg_minimal.c -L$(B) -lrg -lm -o $(B)/librg_minimal
	$(B)/librg_minimal

lib-cxx-check: lib
	$(CXX) $(CXXFLAGS) -I$(B)/include examples/librg_cxx_check.cpp -L$(B) -lrg -lm -o $(B)/librg_cxx_check
	$(B)/librg_cxx_check

# lib-example for each example spec (explicit list, as in spec-check-all), then the C++ check if
# the compiler that $(CXX) names is installed; if not, a LIB_CXX SKIP line (lib-cxx-check alone fails).
lib-check:
	$(MAKE) --no-print-directory lib-example SPEC=spec/amr-warehouse.yaml
	$(MAKE) --no-print-directory lib-example SPEC=spec/hospital-amr.yaml
	$(MAKE) --no-print-directory lib-example SPEC=spec/cobot-cell.yaml
	@if command -v "$(firstword $(CXX))" >/dev/null 2>&1; then \
	  $(MAKE) --no-print-directory lib-cxx-check SPEC=spec/amr-warehouse.yaml; \
	else echo "LIB_CXX SKIP (no C++ compiler: $(firstword $(CXX)) not found)"; fi

clean:
	rm -rf $(B)
