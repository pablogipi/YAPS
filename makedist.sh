#!/bin/bash
mv scripts/sop/pgp_phenomenon_OnLoaded.cmd scripts/sop/pgp_phenomenon_OnLoaded.hscript
tar -cvjf Phenomenon.tbz2 -T distfiles.txt 
mv scripts/sop/pgp_phenomenon_OnLoaded.hscript scripts/sop/pgp_phenomenon_OnLoaded.cmd
