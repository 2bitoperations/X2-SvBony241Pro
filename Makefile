# Makefile for the SVBony SV241 Pro X2 plugin (libx2svbony241pro)
#
#   make                 build the plugin for this OS
#   make install         build, then run ./install.sh
#   make udev-install    Linux: install the udev rule (sudo)
#   make check-deps      verify the plugin links only to OS-provided libraries
#   make dist            stage a release folder in dist/ (used by CI)
#   make clean
#
# The plugin must load on a stock OS with nothing extra installed, so the C++
# runtime is linked statically everywhere it is not part of the OS.

# ── Per-plugin settings (the rest of this file is shared with X2-ZWO-CAA-Rotator) ──
PLUGIN      = x2svbony241pro
UI_FILE     = sv241pro.ui
LIST_FILE   = powercontrollist Svbony.txt
UDEV_RULE   = 99-sv241pro.rules
CXX_SRCS    = main.cpp x2svbony241pro.cpp
SRCS_LINUX  =
SRCS_MACOS  =
SRCS_WIN    =
EXTRA_INC   =
LIBS_MACOS  =
LIBS_WIN    = -lshell32
DIST_DOCS   = README.md LICENSE

# ── Toolchain / platform ─────────────────────────────────────────────────────
ifeq ($(origin CC),default)
  CC  = gcc
endif
ifeq ($(origin CXX),default)
  CXX = g++
endif
GIT_HASH := $(shell git rev-parse --short HEAD 2>/dev/null || echo unknown)
UNAME_S  := $(shell uname -s)
UNAME_M  := $(shell uname -m)

COMMON_FLAGS = -fPIC -fvisibility=hidden -O2 -I. -Ilicensedinterfaces $(EXTRA_INC) \
               -DX2_FLAT_INCLUDES -DHID_API_NO_EXPORT_DEFINE

ifneq (,$(findstring MINGW,$(UNAME_S)))
  PLATFORM    = windows-x64
  TARGET_LIB  = lib$(PLUGIN).dll
  OS_FLAG     = -DSB_WIN_BUILD
  C_SRCS      = $(SRCS_WIN)
  # -static pulls libstdc++, libgcc and winpthread into the DLL, leaving only
  # Windows system DLLs as imports.
  LDFLAGS     = -shared -static -static-libgcc -static-libstdc++
  LDLIBS      = $(LIBS_WIN)
  INSTALLER   = install.ps1 install.cmd
else ifeq ($(UNAME_S),Darwin)
  PLATFORM    = macos-universal
  TARGET_LIB  = lib$(PLUGIN).dylib
  OS_FLAG     = -DSB_MACOSX_BUILD
  C_SRCS      = $(SRCS_MACOS)
  # One universal binary for Apple Silicon and Intel. libc++ ships with macOS.
  MAC_ARCH    = -arch arm64 -arch x86_64 -mmacosx-version-min=10.13
  COMMON_FLAGS += $(MAC_ARCH)
  LDFLAGS     = -dynamiclib $(MAC_ARCH)
  LDLIBS      = $(LIBS_MACOS)
  INSTALLER   = install.sh
else
  ifeq ($(UNAME_M),aarch64)
    PLATFORM  = linux-arm64
  else
    PLATFORM  = linux-$(UNAME_M)
  endif
  TARGET_LIB  = lib$(PLUGIN).so
  OS_FLAG     = -DSB_LINUX_BUILD
  C_SRCS      = $(SRCS_LINUX)
  # Static libstdc++/libgcc, kept private so they can't clash with TheSkyX's
  # own copies. Only glibc remains (its minimum version is set by the build
  # host; CI builds on Debian bullseye = glibc 2.31).
  LDFLAGS     = -shared -pthread -static-libstdc++ -static-libgcc \
                -Wl,--exclude-libs,ALL -Wl,-z,defs -Wl,--as-needed
  LDLIBS      =
  INSTALLER   = install.sh $(UDEV_RULE)
endif

CXXFLAGS = $(COMMON_FLAGS) -fvisibility-inlines-hidden -Wall -Wextra $(OS_FLAG) \
           -std=gnu++11 -DGIT_HASH=\"$(GIT_HASH)\"
# Vendored third-party C is compiled without warnings; our own C keeps them.
CFLAGS   = $(COMMON_FLAGS) -std=gnu99 $(if $(findstring third_party,$<),-w,-Wall -Wextra)

# BUILD_NUMBER is passed from CI (git commit count): make BUILD_NUMBER=42
ifdef BUILD_NUMBER
  CXXFLAGS += -DBUILD_NUMBER=$(BUILD_NUMBER)
endif

OBJS = $(CXX_SRCS:.cpp=.o) $(C_SRCS:.c=.o)

.PHONY: all clean validate_ui install udev-install check-deps dist

all: validate_ui $(TARGET_LIB)

validate_ui:
	@if command -v uic >/dev/null 2>&1; then \
		echo "Validating $(UI_FILE)..."; \
		uic "$(UI_FILE)" > /dev/null || (echo "UI validation failed!" && exit 1); \
		echo "UI OK."; \
	else \
		echo "uic not found, skipping UI validation."; \
	fi

$(TARGET_LIB): $(OBJS)
	$(CXX) $(LDFLAGS) -o $@ $^ $(LDLIBS)
ifeq ($(UNAME_S),Darwin)
	strip -x $@
	codesign --force --sign - $@
else
	strip --strip-unneeded $@
endif

%.o: %.cpp
	$(CXX) $(CXXFLAGS) -c $< -o $@

%.o: %.c
	$(CC) $(CFLAGS) $(OS_FLAG) -c $< -o $@

check-deps: $(TARGET_LIB)
	bash scripts/check-deps.sh $(TARGET_LIB)

install: all
	./install.sh

udev-install:
	./install.sh --udev-only

dist: all check-deps
	rm -rf dist
	mkdir -p "dist/$(PLUGIN)-$(PLATFORM)"
	cp $(TARGET_LIB) "$(UI_FILE)" "$(LIST_FILE)" $(INSTALLER) $(wildcard $(DIST_DOCS)) "dist/$(PLUGIN)-$(PLATFORM)/"

clean:
	rm -f lib$(PLUGIN).so lib$(PLUGIN).dylib lib$(PLUGIN).dll \
	      $(CXX_SRCS:.cpp=.o) $(SRCS_LINUX:.c=.o) $(SRCS_MACOS:.c=.o) $(SRCS_WIN:.c=.o)
	rm -rf dist
