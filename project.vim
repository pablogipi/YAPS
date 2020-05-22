"
" Project Setup Script for TDVim
"

" CPP project settings: 
if &filetype == "cpp" || &filetype == "c"
    " Add tags HDK tags

    " Set build command
    if utils#GetOS() == 3
        set tags+=/dev/share/hdk.tags
        set tags+=/dev/share/libstdc++.tags
        "Windows
        "set makeprg=nmake\ -f\ MakefileH17.nmake\ all
        set makeprg=nmake\ -f\ Makefile.nmake\ all
    endif
endif

" Python project settings: 
"if &filetype == "python"
    "" Add tags HOU tags
    "set tags+=hou.tags
"endif

" Vim project settings: 
"if &filetype == "vim"
"endif

" Add folder to file search paths: 
" set path += /apps/myapp/myincludes/*

" Debug Gutentags:
"let g:gutentags_trace = 1
