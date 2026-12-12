# STM32 빌드 / ST-LINK 플래시

`StlinkTool.exe`를 실행합니다. Windows와 .NET Framework 4.5 이상,
STM32CubeIDE 및 STM32CubeProgrammer(ST-LINK 드라이버 포함)가 필요합니다.
CubeIDE에 포함된 STM32CubeProgrammer도 사용할 수 있습니다.

1. `.project`와 `.cproject`가 있는 STM32CubeIDE 프로젝트 폴더를 선택합니다.
2. **빌드 (Debug)**를 누르면 별도의 임시 Eclipse 작업 공간에서 Debug 구성을 빌드하고
   성공 시 `Debug\<프로젝트 이름>.bin`을 선택합니다. CubeIDE의 프로젝트 설정과
   빌드 후 작업이 그대로 실행됩니다.
3. 다른 펌웨어를 기록하려면 **파일 선택**으로 BIN 파일을 선택합니다.
4. 플래시 주소를 확인하고 **플래시**를 누릅니다. 확인 후 ST-LINK SWD로
   기록, 검증, 리셋합니다. 기존 펌웨어가 덮어써집니다.
5. **빌드+플래시**를 누르면 빌드가 성공했을 때 결과 BIN으로 바로 플래시
   확인 창이 열립니다. 빌드가 실패하면 플래시하지 않습니다.

기본 주소 `0x08000000`은 이 프로젝트의 내부 FLASH 시작 주소입니다.
다른 대상이나 BIN에는 올바른 주소를 직접 확인하세요. 도구가 자동 검색되지 않으면
각 실행 파일 선택 버튼으로 `stm32cubeidec.exe`와
`STM32_Programmer_CLI.exe`를 지정하세요. 빌드 및 플래시 결과는 로그에 표시됩니다.
CubeIDE가 `libc_nano` 링커 안내를 오류로 잘못 분류한 경우에는 해당 안내만
확인하여 처리하며, 실제 컴파일 또는 빌드 오류는 실패로 표시합니다.

소스 수정 후 실행 파일을 다시 만들려면 이 폴더에서 다음 명령을 실행합니다.

```powershell
& "$env:WINDIR\Microsoft.NET\Framework64\v4.0.30319\csc.exe" /nologo /target:winexe /win32icon:stm32.ico /out:StlinkTool.exe /reference:System.Windows.Forms.dll /reference:System.Drawing.dll /reference:System.Xml.Linq.dll StlinkTool.cs
```
