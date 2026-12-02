# mingw32-make (Windows, MinGW-w64) ou make (Linux)
# O controlador (CHRONOS, qlpv_mpc, modelo, estimador) fica em ../comum, compartilhado com o firmware.
# O ensaio real é pelo TraceView (BTP, firmware/src/main.cpp); aqui fica só a simulação.
CC      = gcc
CFLAGS  = -O2 -std=c99 -Wall -Wextra -I../comum
LDLIBS  = -lm
ifeq ($(OS),Windows_NT)
LDLIBS += -lwinmm
endif

COMUM  = $(addprefix ../comum/,excita.c estimador.c qlpv_mpc.c modelo.c chronos.c config.c controlador.c planta.c mpc_acados.c)
NUCLEO = $(COMUM) periodo.c
HDRS   = *.h ../comum/*.h

# NMPC no acados (mpc.solver = acados): código gerado por ../comum/acados/gera.py + bibliotecas do submódulo
# (firmware/extern/acados, compilado com BLASFEO/HPIPM GENERIC: ver README)
ACADOS  = ../firmware/extern/acados
GERADO  = ../comum/acados/gerado
AC_INC  = -DUSA_ACADOS -I$(ACADOS) -I$(ACADOS)/include -I$(ACADOS)/include/blasfeo/include \
          -I$(ACADOS)/include/hpipm/include -I$(GERADO) -I$(GERADO)/furuta_model -I$(GERADO)/furuta_constraints
AC_SRC  = $(wildcard $(GERADO)/*.c $(GERADO)/furuta_model/*.c $(GERADO)/furuta_constraints/*.c)
AC_LIB  = $(ACADOS)/lib/acados.lib $(ACADOS)/lib/hpipm.lib $(ACADOS)/lib/blasfeo.lib

all: sim.exe sim_f.exe

sim_acados.exe: sim.c $(NUCLEO) $(AC_SRC) $(HDRS)
	$(CC) $(CFLAGS) $(AC_INC) -o $@ sim.c $(NUCLEO) $(AC_SRC) $(AC_LIB) $(LDLIBS)

# análise: plano do CHRONOS x solução do acados no custo do NLP exato, no mesmo estado (analise_planos.c)
analise_planos.exe: analise_planos.c $(NUCLEO) $(AC_SRC) $(HDRS)
	$(CC) $(CFLAGS) $(AC_INC) -o $@ analise_planos.c $(NUCLEO) $(AC_SRC) $(AC_LIB) $(LDLIBS)

# controle do pêndulo real pelo PC (furuta -ext), pela ponte TCP local do TraceView (ext_ctl.c; só Windows)
ext_ctl.exe: ext_ctl.c $(NUCLEO) $(HDRS)
	$(CC) $(CFLAGS) -o $@ ext_ctl.c $(NUCLEO) $(LDLIBS) -lws2_32

ext_ctl_acados.exe: ext_ctl.c $(NUCLEO) $(AC_SRC) $(HDRS)
	$(CC) $(CFLAGS) $(AC_INC) -o $@ ext_ctl.c $(NUCLEO) $(AC_SRC) $(AC_LIB) $(LDLIBS) -lws2_32

# acados com outro N (gerado à parte para não mexer no do firmware):
#   ../.venv/Scripts/python ../comum/acados/gera.py --N 40 --saida acados_N40
#   mingw32-make ext_ctl_acados_N40.exe sim_acados_N40.exe
ACN_INC = $(subst $(GERADO),acados_N$*,$(AC_INC))
ACN_SRC = $(wildcard acados_N$*/*.c acados_N$*/furuta_model/*.c acados_N$*/furuta_constraints/*.c)
.SECONDEXPANSION:
ext_ctl_acados_N%.exe: ext_ctl.c $(NUCLEO) $(HDRS) $$(wildcard acados_N$$*/*.c)
	$(CC) $(CFLAGS) $(ACN_INC) -o $@ ext_ctl.c $(NUCLEO) $(ACN_SRC) $(AC_LIB) $(LDLIBS) -lws2_32
sim_acados_N%.exe: sim.c $(NUCLEO) $(HDRS) $$(wildcard acados_N$$*/*.c)
	$(CC) $(CFLAGS) $(ACN_INC) -o $@ sim.c $(NUCLEO) $(ACN_SRC) $(AC_LIB) $(LDLIBS)

# teste do furuta -excita na planta simulada (excita_sim.c)
excita_sim.exe: excita_sim.c $(NUCLEO) $(HDRS)
	$(CC) $(CFLAGS) -o $@ excita_sim.c $(NUCLEO) $(LDLIBS)

sim.exe: sim.c $(NUCLEO) $(HDRS)
	$(CC) $(CFLAGS) -o $@ sim.c $(NUCLEO) $(LDLIBS)

# simulação com o controlador em float, como no ESP32 (planta e o resto continuam em double)
OBJF = $(patsubst ../comum/%.c,obj_f/%.o,$(COMUM))
obj_f/%.o: ../comum/%.c $(HDRS)
	@mkdir -p obj_f
	$(CC) $(CFLAGS) -DREAL_FLOAT -DCHRONOS_FIXO -Werror=double-promotion -c -o $@ $<

sim_f.exe: sim.c periodo.c $(OBJF) $(HDRS)
	$(CC) $(CFLAGS) -DREAL_FLOAT -o $@ sim.c periodo.c $(OBJF) $(LDLIBS)

clean:
	rm -rf *.exe *.csv obj_f

# heap pedido na criação, CHRONOS x acados (mede_heap.c; conta malloc/calloc pelo --wrap)
mede_heap.exe: mede_heap.c $(NUCLEO) $(AC_SRC) $(HDRS)
	$(CC) $(CFLAGS) $(AC_INC) -o $@ mede_heap.c $(NUCLEO) $(AC_SRC) $(AC_LIB) $(LDLIBS) \
	      -Wl,--wrap=malloc,--wrap=calloc,--wrap=realloc
