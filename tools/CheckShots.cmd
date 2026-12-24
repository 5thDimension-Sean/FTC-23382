@echo off
setlocal
pushd "%~dp0.."
set "out=TeamCode\build\shot-check"
javac -sourcepath TeamCode/src/main/java -d "%out%" TeamCode\src\main\java\org\firstinspires\ftc\teamcode\pedro\ShotTable.java tools\CheckShots.java tools\CheckPairedFeed.java && java -cp "%out%" CheckShots %* && java -cp "%out%" org.firstinspires.ftc.teamcode.pedro.deprecated.competition1.CheckPairedFeed
set "result=%errorlevel%"
popd
exit /b %result%
