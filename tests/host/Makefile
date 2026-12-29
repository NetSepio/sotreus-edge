# Host-side unit tests for pure-C firmware modules (no ESP-IDF needed).
CC ?= cc
CFLAGS ?= -std=c11 -Wall -Wextra -Werror -O1 -g -fsanitize=address,undefined
SRC = test_main.c ../../main/edge_util.c ../../main/edge_dns.c ../../main/edge_image.c ../../main/edge_health_rules.c ../../main/edge_watch_rules.c ../../main/edge_seal.c ../../main/mesh/mesh_policy.c ../../main/mesh/mesh_db.c ../../main/mesh/mesh_nodes.c ../../main/mesh/mesh_radio.c ../../main/mesh/mesh_pb.c ../../main/mesh/mesh_crypto.c ../../main/mesh/mesh_pb_ext.c ../../main/mesh/mesh_admin.c
INC = -Istub -I../../main -I../../main/mesh

build/test: $(SRC) Makefile
	@mkdir -p build
	$(CC) $(CFLAGS) $(INC) $(SRC) -lm -o $@

# The radio driver against a simulated chip (stub/ stands in for the ESP-IDF drivers).
build/test_sx1262: test_sx1262.c ../../main/mesh/sx1262.c ../../main/mesh/sx1262.h Makefile
	@mkdir -p build
	$(CC) $(CFLAGS) -Wno-unused-parameter -Wno-missing-field-initializers $(INC) test_sx1262.c ../../main/mesh/sx1262.c -o $@

.PHONY: test clean
test: build/test build/test_sx1262
	./build/test
	./build/test_sx1262

clean:
	rm -rf build
