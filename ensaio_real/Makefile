# mingw32-make (Windows, MinGW-w64). Ferramentas do pêndulo real: o mesmo controlador do ESP32 (../comum) rodando
# no PC pela ponte TCP do TraceView (ext_ctl.c) e o teste do furuta -excita na planta simulada (excita_sim.c).
CC      = gcc
CFLAGS  = -O2 -std=c99 -Wall -Wextra -I../comum
LDLIBS  = -lm -lwinmm -lws2_32
NUCLEO  = $(addprefix ../comum/,excita.c estimador.c qlpv_mpc.c modelo.c chronos.c config.c controlador.c planta.c mpc_acados.c periodo.c)
HDRS    = ../comum/*.h

ACADOS  = ../firmware/extern/acados
GERADO  = ../comum/acados/gerado
AC_INC  = -DUSA_ACADOS -I$(ACADOS) -I$(ACADOS)/include -I$(ACADOS)/include/blasfeo/include \
          -I$(ACADOS)/include/hpipm/include -I$(GERADO) -I$(GERADO)/furuta_model -I$(GERADO)/furuta_constraints
AC_SRC  = $(wildcard $(GERADO)/*.c $(GERADO)/furuta_model/*.c $(GERADO)/furuta_constraints/*.c)
AC_LIB  = $(ACADOS)/lib/acados.lib $(ACADOS)/lib/hpipm.lib $(ACADOS)/lib/blasfeo.lib

all: ext_ctl.exe

ext_ctl.exe: ext_ctl.c $(NUCLEO) $(HDRS)
	$(CC) $(CFLAGS) -o $@ ext_ctl.c $(NUCLEO) $(LDLIBS)

ext_ctl_acados.exe: ext_ctl.c $(NUCLEO) $(AC_SRC) $(HDRS)
	$(CC) $(CFLAGS) $(AC_INC) -o $@ ext_ctl.c $(NUCLEO) $(AC_SRC) $(AC_LIB) $(LDLIBS)

# acados com outro N, gerado em ../simulacao/acados_N<N> (gera.py --N <N> --saida ../simulacao/acados_N<N>)
ACN_INC = $(subst $(GERADO),../simulacao/acados_N$*,$(AC_INC))
ACN_SRC = $(wildcard ../simulacao/acados_N$*/*.c ../simulacao/acados_N$*/furuta_model/*.c ../simulacao/acados_N$*/furuta_constraints/*.c)
.SECONDEXPANSION:
ext_ctl_acados_N%.exe: ext_ctl.c $(NUCLEO) $(HDRS) $$(wildcard ../simulacao/acados_N$$*/*.c)
	$(CC) $(CFLAGS) $(ACN_INC) -o $@ ext_ctl.c $(NUCLEO) $(ACN_SRC) $(AC_LIB) $(LDLIBS)

excita_sim.exe: excita_sim.c $(NUCLEO) $(HDRS)
	$(CC) $(CFLAGS) -o $@ excita_sim.c $(NUCLEO) $(LDLIBS)

clean:
	rm -f *.exe
