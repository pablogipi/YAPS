#!/usr/bin/env bash 

#
# Get all mantra properties from mantra command and save them in a mantraProperties.txt file
#

CURDIR=`pwd`

cd $HT/include

echo "Building ctags from $HT/include"

ctags -R --sort=foldcase --c++-kinds=+p --fields=+iaS --extra=+q --language-force=C++ --tag-relative=yes -o $CURDIR/hdk.tags \
    AU \
    BM \
    BV \
    CE \
    CH \
    CHOP \
    CL \
    CMD \
    COP2 \
    CVEX \
    dae \
    DAE \
    DD \
    DEP \
    DM \
    DOP \
    DTUI \
    EXPR \
    FS \
    GA \
    GABC \
    GAS \
    GD \
    GDT \
    GEO \
    GOP \
    GP \
    GQ \
    GR \
    GT \
    GU \
    GUI \
    HAPI \
    HOM \
    IMG \
    IMG3D \
    KIN \
    MGR \
    MOT \
    MSS \
    OBJ \
    OP \
    OP3D \
    openvdb \
    PI \
    POP \
    POPNET \
    PRM \
    PXL \
    PY \
    RBD \
    RE \
    ROP \
    RU \
    SHOP \
    SI \
    SIM \
    SIMZ \
    SOP \
    SYS \
    TAKE \
    TIL \
    TS \
    UI \
    UT \
    VEX \
    VGEO \
    VM \
    VOP \
    VOPNET \
    VRAY\
/

cd $CURDIR
echo "Ctags saved on $CURDIR/hdk.tags"



