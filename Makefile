# Makefile
# 
#
# Geo OS name for UNIX
OS_NAME := $(shell uname -s)

#SOURCES = SOP_MeshDeformer.cpp pgpPartition.cpp
ifeq ($(OS_NAME),Darwin)
	DSONAME = SOP_YAPS.dylib   
else
	DSONAME = SOP_YAPS.so   
endif
SOURCES = SOP_YAPS.cpp YAPS_Field.cpp YAPS_Util.cpp

# Use the highest optimization level.
#OPTIMIZER = -O3

# Preprocessor flags
CXXFLAGS = -DIGNORE_HDK_DEPRECATIONS -std=c++0x
ifeq ($(HOUDINI_MAJOR_RELEASE), 15)
	CXXFLAGS = -std=c++0x
	CXX = g++481
endif

# Libraries:
# For Dneg compile
#ifdef SHOW
	#LIBDIRS = -L/apps/Linux64/gcc/gcc446/lib64
	#LIBS = -Wl,-rpath /apps/Linux64/gcc/gcc446/lib64
#endif
#LIBS = -Wl,-stdlib=libstdc++,-lstdc++

# Icon
#ICONS = SOP_dnMeshDeformer.svg

# Install dir
# Home
#INSTDIR = $(HOME)/tools/$(SHOW)/houdini/$(HOUDINI_MAJOR_RELEASE).$(HOUDINI_MINOR_RELEASE)/
# Project
#INSTDIR = /tools/$(SHOW)/houdini/$(HOUDINI_MAJOR_RELEASE).$(HOUDINI_MINOR_RELEASE)/Linux64/dso/$(HOUDINI_BUILD_VERSION)/
# Dev
INSTDIR = ./$(HOUDINI_MAJOR_RELEASE).$(HOUDINI_MINOR_RELEASE)

###############################################################################
# For GNU make, use this line:
#      include $(HFS)/toolkit/makefiles/Makefile.gnu
# For Microsoft Visual Studio's nmake use this line instead
#      !INCLUDE $(HFS)/toolkit/makefiles/Makefile.nmake
#
include $(HFS)/toolkit/makefiles/Makefile.gnu

# Add debug build
debug: CXXFLAGS +=  -g -ggdb -DDEBUG -DUT_DEBUG
debug: 		default

# Packaging for DNeg
ifdef SHOW
DNPKG = dnpkg.panic
# package version for this release
VERSION = 0.2
PACKAGE = SOP_YAP
cycle: install
	$(DNPKG) cycle -f $(PACKAGE) $(VERSION) $(USER)
	@echo ---------------------------
	@echo $(PACKAGE) $(VERSION) installed locally!

debugcycle: debuginstall
	$(DNPKG) cycle -f $(PACKAGE) $(VERSION) $(USER)
	@echo ---------------------------
	@echo $(PACKAGE) $(VERSION) installed locally!
endif

