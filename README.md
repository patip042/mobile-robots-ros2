[README.md](https://github.com/user-attachments/files/36700013/README.md)
# Mobile Lab – symulacja robotów mobilnych w ROS 2 Jazzy

Projekt zawiera pięć stanowisk do ćwiczeń z kinematyki robotów mobilnych. Gazebo symuluje ruch robota, RViz wyświetla jego model, a JupyterLab służy do wykonywania ćwiczeń.

## 1. Przygotuj komputer

Instrukcja dotyczy systemu Windows z WSL 2 na komputerze z procesorem Intel lub AMD (x86-64).

- Uruchom Docker Desktop z włączoną integracją z Ubuntu w WSL 2.
  Aby sprawdzić lub włączyć integrację na innym komputerze:
1. Uruchom Docker Desktop w Windows.
2. Kliknij ikonę koła zębatego (Settings).
3. W zakładce General sprawdź opcję Use the WSL 2 based engine.
4. Przejdź do Resources → WSL Integration.
5. Włącz integrację dla Ubuntu.
6. Kliknij Apply lub Apply & Restart.
   
- Upewnij się, że w WSL jest zainstalowany Git.
- Przy pierwszym uruchomieniu zapewnij dostęp do internetu. Docker pobierze gotowy obraz środowiska. Nie musisz instalować ROS 2 na komputerze.

## 2. Pobierz projekt i uruchom środowisko

Otwórz **terminal WSL w Windows**. Wykonaj kolejno:

```bash
git clone https://github.com/patip042/mobile-robots-ros2.git
cd mobile-robots-ros2
docker compose up -d
```

Po zakończeniu pobierania otwórz w **przeglądarce Windows** adres [http://localhost:6082](http://localhost:6082). Powinien pojawić się pulpit Ubuntu.

## 3. Uruchom jedno stanowisko

Na **pulpicie Ubuntu w przeglądarce** otwórz terminal. Wybierz jedno stanowisko i wykonaj polecenie z odpowiedniego wiersza.

| Stanowisko | Rodzaj napędu | Polecenie |
|---|---|---|
| S1 | Różnicowy (Diff-drive) | `ros2 launch mobile_lab robot.launch.py robot:=diff` |
| S2 | Skid-steer | `ros2 launch mobile_lab robot.launch.py robot:=skid` |
| S3 | Ackermann | `ros2 launch mobile_lab robot.launch.py robot:=ackermann` |
| S4 | Swerve | `ros2 launch mobile_lab robot.launch.py robot:=swerve` |
| S5 | Mecanum | `ros2 launch mobile_lab robot.launch.py robot:=mecanum` |

Poczekaj, aż model pojawi się w Gazebo i RViz. Pozostaw terminal otwarty. Aby zmienić stanowisko, zatrzymaj symulację skrótem **Ctrl+C** i poczekaj na zamknięcie obu okien.

## 4. Otwórz ćwiczenie w JupyterLab

1. Na **pulpicie Ubuntu** uruchom Firefox i otwórz [http://localhost:8888](http://localhost:8888). JupyterLab uruchamia się automatycznie.
2. Jeśli pojawi się ekran logowania, otwórz **drugi terminal na pulpicie Ubuntu** i wpisz:

   ```bash
   /opt/mobile-lab-venv/bin/jupyter server list
   ```

3. Skopiuj wartość po `token=` z adresu serwera na porcie 8888. Wklej ją w pole **Password or token** i kliknij **Log in**. Nie udostępniaj tokenu.
4. Otwórz folder `student` i wybierz ćwiczenie zgodne z numerem uruchomionego stanowiska. Na przykład dla S1 otwórz `S1_cw2_kinematyka_odwrotna.ipynb`.
5. Czytaj instrukcje i wykonuj komórki po kolei skrótem **Shift+Enter**. Zapisuj zmiany skrótem **Ctrl+S**.

Folder `solutions` zawiera rozwiązania. Zapisane zmiany w notebookach znajdziesz na komputerze w katalogu `mobile-robots-ros2/notebooks`.

## 5. Zakończ pracę

Zapisz notebook. W terminalu Ubuntu, w którym działa symulacja, naciśnij **Ctrl+C**. Następnie w **terminalu WSL**, w katalogu z plikiem `compose.yaml`, wykonaj:

```bash
docker compose stop
```

Przy kolejnej sesji uruchom Docker Desktop, przejdź w WSL do katalogu projektu i wykonaj `docker compose up -d`. Nie pobieraj repozytorium ponownie.

