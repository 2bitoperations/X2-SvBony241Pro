# Makefile for the SVBony SV241 Pro X2 plugin (libx2svbony241pro)
#
#   make                 build the plugin for this OS
#   make check           dependency check (+ any plugin-specific checks)
#   make install         build, then run install.sh
#   make udev-install    Linux: install the udev rule (sudo)
#   make dist            build, check, and stage a release folder in $(OUT)/dist
#   make clean
#
#   make OUT=<dir>       put all build output in <dir> (needed on mounts that
#                        can't execute binaries, e.g. the rclone Drive mount)
#   make PLATFORM=windows CXX=x86_64-w64-mingw32-g++-posix CC=x86_64-w64-mingw32-gcc-posix
#                        cross-build (PLATFORM = linux | macos | windows)
#
# The plugin must load on a stock OS with nothing extra installed, so the C++
# runtime is linked statically everywhere it is not part of the OS.

# ── Per-plugin settings (the shared part below is identical in all X2 plugins) ──
PLUGIN        = x2svbony241pro
VERSION_MAJOR = 1
UI_FILE       = sv241pro.ui
LIST_FILE     = powercontrollist Svbony.txt
UDEV_RULE     = 99-sv241pro.rules
SRCS          = main.cpp x2svbony241pro.cpp
SRCS_LINUX    =
SRCS_MACOS    =
SRCS_WIN      =
EXTRA_INC     =
LIBS_MACOS    =
LIBS_WIN      = -lshell32
EXTRA_TARGETS =
EXTRA_CHECKS  =
DIST_EXTRA    = README.md LICENSE

# ══ Shared part ═══════════════════════════════════════════════════════════════
# EXTRA_TARGETS: more binaries `make all` builds (rules at the bottom).
# EXTRA_CHECKS:  more targets `make check` runs.
OUT ?= .
ifeq ($(strip $(OUT)),)
  $(error OUT must not be empty (clean would remove /obj-* and /dist))
endif
ifeq ($(origin CC),default)
  CC  = gcc
endif
ifeq ($(origin CXX),default)
  CXX = g++
endif

GIT_HASH := $(shell git rev-parse --short HEAD 2>/dev/null || echo unknown)

ifndef PLATFORM
  UNAME_S := $(shell uname -s)
  ifneq (,$(findstring MINGW,$(UNAME_S)))
    PLATFORM = windows
  else ifeq ($(UNAME_S),Darwin)
    PLATFORM = macos
  else
    PLATFORM = linux
  endif
endif

COMMON_FLAGS = -O2 -fvisibility=hidden -I. -Ilicensedinterfaces $(EXTRA_INC) \
               -DX2_FLAT_INCLUDES -DHID_API_NO_EXPORT_DEFINE

ifeq ($(PLATFORM),windows)
  PLATFORM_TAG = windows-x64
  TARGET_LIB   = lib$(PLUGIN).dll
  EXE          = .exe
  OS_FLAG      = -DSB_WIN_BUILD
  OS_SRCS      = $(SRCS_WIN)
  # -static pulls libstdc++, libgcc and winpthread in, leaving only Windows
  # system DLLs as imports. Exports: only the dllexport'd entry points.
  LIB_LDFLAGS  = -shared -s -static -static-libgcc -static-libstdc++
  EXE_LDFLAGS  = -s -static -static-libgcc -static-libstdc++
  OS_LIBS      = $(LIBS_WIN)
  INSTALLER    = install.ps1 install.cmd
else ifeq ($(PLATFORM),macos)
  PLATFORM_TAG = macos-universal
  TARGET_LIB   = lib$(PLUGIN).dylib
  OS_FLAG      = -DSB_MACOSX_BUILD
  OS_SRCS      = $(SRCS_MACOS)
  # One universal binary for Apple Silicon and Intel. libc++ ships with macOS.
  COMMON_FLAGS += -arch arm64 -arch x86_64 -mmacosx-version-min=10.13
  LIB_LDFLAGS  = -dynamiclib -Wl,-x -exported_symbols_list exports.macos
  EXE_LDFLAGS  =
  OS_LIBS      = $(LIBS_MACOS)
  INSTALLER    = install.sh
else
  ARCH        := $(shell $(CXX) -dumpmachine | cut -d- -f1)
  PLATFORM_TAG = linux-$(subst aarch64,arm64,$(ARCH))
  TARGET_LIB   = lib$(PLUGIN).so
  OS_FLAG      = -DSB_LINUX_BUILD
  OS_SRCS      = $(SRCS_LINUX)
  COMMON_FLAGS += -fPIC
  # Static libstdc++/libgcc, kept private so they can't clash with TheSkyX's
  # own copies; only glibc remains (CI builds on Debian bullseye: glibc 2.31).
  LIB_LDFLAGS  = -shared -s -pthread -static-libstdc++ -static-libgcc \
                 -Wl,--version-script=exports.linux -Wl,--exclude-libs,ALL \
                 -Wl,-z,defs -Wl,--as-needed
  EXE_LDFLAGS  = -pthread -static-libstdc++ -static-libgcc
  OS_LIBS      =
  INSTALLER    = install.sh $(UDEV_RULE)
endif

VERSION_FLAGS = -DPLUGIN_VERSION_MAJOR=$(VERSION_MAJOR) -DGIT_HASH=\"$(GIT_HASH)\"
ifdef BUILD_NUMBER
  # CI passes the git commit count: make BUILD_NUMBER=42
  VERSION_FLAGS += -DBUILD_NUMBER=$(BUILD_NUMBER)
endif

CXXFLAGS = $(COMMON_FLAGS) -fvisibility-inlines-hidden -std=gnu++11 -fno-exceptions -Wall -Wextra \
           $(OS_FLAG) $(VERSION_FLAGS)
# Vendored third-party C is compiled without warnings; our own C keeps them.
CFLAGS   = $(COMMON_FLAGS) -std=gnu99 $(OS_FLAG) \
           $(if $(findstring third_party,$<),-w,-Wall -Wextra)

OBJDIR = $(OUT)/obj-$(PLATFORM)
OBJS   = $(addprefix $(OBJDIR)/,$(patsubst %.c,%.o,$(patsubst %.cpp,%.o,$(SRCS) $(OS_SRCS))))
LIB    = $(OUT)/$(TARGET_LIB)
DIST   = $(OUT)/dist/$(PLUGIN)-$(PLATFORM_TAG)

.PHONY: all check check-deps validate_ui install udev-install dist clean

all: validate_ui $(LIB) $(EXTRA_TARGETS)

validate_ui:
	@if command -v uic >/dev/null 2>&1; then \
		echo "Validating $(UI_FILE)..."; \
		uic "$(UI_FILE)" > /dev/null || (echo "UI validation failed!" && exit 1); \
		echo "UI OK."; \
	else \
		echo "uic not found, skipping UI validation."; \
	fi

$(LIB): $(OBJS)
	$(CXX) $(COMMON_FLAGS) $(LIB_LDFLAGS) -o $@ $^ $(OS_LIBS)
ifeq ($(PLATFORM),macos)
	codesign --force --sign - $@
endif

$(OBJDIR)/%.o: %.cpp $(wildcard *.h)
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(OBJDIR)/%.o: %.c $(wildcard *.h)
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

check-deps: $(LIB)
	bash scripts/check-deps.sh $(LIB)

check: check-deps $(EXTRA_CHECKS)

install: all
	OUT=$(OUT) bash install.sh

udev-install:
	bash install.sh --udev-only

dist: all check
	rm -rf "$(DIST)"
	mkdir -p "$(DIST)"
	cp $(LIB) $(EXTRA_TARGETS) "$(UI_FILE)" "$(LIST_FILE)" $(INSTALLER) \
	   $(wildcard $(DIST_EXTRA)) "$(DIST)/"

clean:
	rm -rf $(OUT)/obj-* $(OUT)/dist $(EXTRA_TARGETS) $(OUT)/test_* \
	       $(OUT)/lib$(PLUGIN).so $(OUT)/lib$(PLUGIN).dylib $(OUT)/lib$(PLUGIN).dll

# `make print-VERSION_MAJOR` etc. (used by CI)
print-%:
	@echo $($*)

# ══ Per-plugin rules ══════════════════════════════════════════════════════════
