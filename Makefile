DESCRIPTION = Garmin Nexus Fast Data eXchange protocol decoder

DEPS = eclip

dep_eclip = git https://github.com/mbj4668/eclip.git

ESCRIPT_FILE = bin/fdx
ESCRIPT_MODULE = fdx_script

include erl.mk

all: bin/fdx

erl.mk:
	curl -s -O https://raw.githubusercontent.com/mbj4668/erl.mk/main/$@

clean: fdx-clean

fdx-clean:
	rm -f $(ESCRIPT_FILE)
