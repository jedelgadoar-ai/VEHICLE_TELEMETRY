# Publicar VEHICLE TELEMETRY en GitHub

Este paquete está preparado localmente para convertirse en un repositorio Git. No contiene un enlace remoto porque el repositorio remoto debe crearse dentro de tu cuenta de GitHub.

## 1. Crear el repositorio remoto

1. Entra a GitHub y crea un repositorio llamado `VEHICLE_TELEMETRY`.
2. Para que el docente pueda abrir el enlace, selecciona **Public** si está permitido compartir públicamente el código. Si prefieres **Private**, tendrás que invitar al docente o concederle acceso.
3. Créalo vacío: no agregues README, `.gitignore` ni licencia desde GitHub, porque ya están incluidos en este paquete.
4. Copia la URL HTTPS del repositorio recién creado.

## 2. Publicar desde PowerShell

Extrae el ZIP, abre PowerShell en la carpeta `VEHICLE_TELEMETRY_GITHUB_READY` y ejecuta:

```powershell
# Si Git no reconoce tu identidad, configúrala una vez:
# git config --global user.name "Tu nombre"
# git config --global user.email "tu-correo"

if (!(Test-Path .git)) {
    git init -b main
}

git add .
git status

git commit -m "Initial VEHICLE TELEMETRY V5 documentation and firmware"

$remote = Read-Host "Pega la URL HTTPS del repositorio vacío de GitHub"
git remote add origin $remote
git push -u origin main
```

Si el repositorio ya tiene un remoto `origin`, no repitas `git remote add`; consulta con `git remote -v` y usa la URL correcta.

## 3. Verificar acceso del docente

1. Abre el enlace del repositorio en una ventana privada/incógnito.
2. Comprueba que carga el README y permite abrir `docs/` y `presentacion/`.
3. Copia el enlace del repositorio y pégalo en la fila de tu nombre en la hoja indicada en Classroom.
4. Registra también los enlaces a la presentación y al informe, tal como solicita el profesor.

## 4. Privacidad y contenido

No se incluyeron LOG crudos ni CSV de recorridos porque pueden contener coordenadas o información de ubicación. Las capturas incorporadas son evidencias de banco; revisar cualquier evidencia adicional antes de hacer público el repositorio. No se ha añadido una licencia de software: define una con los autores antes de autorizar reutilización del código.
