@echo off
setlocal enabledelayedexpansion
set "prefix=capacitor"
set "num=1"
for %%f in (*.jpg *.jpeg *.png) do (
    ren "%%f" "!prefix!_!num!.jpg"
    set /a num+=1
)