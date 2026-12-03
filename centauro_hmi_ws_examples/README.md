# centauro_hmi_ws_examples

Clientes WebSocket ejecutables que sirven para probar y entender el contrato de
la HMI sin escribir código. Se conectan al servidor WebSocket del backend,
independientemente de si los proveedores ROS son reales o simulados.

Si es la primera vez que ves este repositorio, empieza por el
[README raíz](../README.md).

## Antes de empezar

1. El backend tiene que estar arrancado:
   `ros2 launch teleoperation_websocket websocket.launch.py`
   (usa la configuración del robot real por defecto).
2. En la terminal donde lances los ejemplos:
   `source /opt/ros/jazzy/setup.bash && source "$ROS_WS/install/setup.bash"`
   (`ROS_WS` es la ruta de tu workspace colcon).

## Orden recomendado

Para alguien que ve esto por primera vez:

```bash
# 1. ¿Hay conexión? No mueve el robot.
ros2 run centauro_hmi_ws_examples ws_protocol_smoke_test

# 2. Ciclo completo de teleoperación: habilitar, velocidad, jog, deshabilitar.
ros2 run centauro_hmi_ws_examples ws_teleoperation_demo

```

Los ejemplos de planificación, ejecución y cancelación usan la interfaz
universal del brazo y requieren los proveedores ROS de producción. No se
implementan estas funciones en el mock. Los servicios opcionales de poses
simuladas también devuelven fallo.
El smoke test requiere un servicio de listado de poses funcional; informa del
fallo si el servicio no está disponible o responde sin éxito.
El segundo ejemplo puede mover un robot real: úsalo solo en condiciones seguras.

## Clientes disponibles

| Ejecutable | Qué hace | Argumentos propios |
| --- | --- | --- |
| `ws_protocol_smoke_test` | Espera un mensaje de telemetría y pide el catálogo de poses. No mueve el robot. | — |
| `ws_send_command_demo` | Envía un comando suelto y muestra la respuesta. | `name` (posicional), `--payload` (JSON, `{}`) |
| `ws_teleoperation_demo` | Secuencia completa: habilita teleoperación, fija velocidad, hace jog y deshabilita. | — |
| `ws_jog_for_seconds_demo` | Mantiene el jog articular durante N segundos, reenviando deadman y jog. | `seconds` (posicional), `--velocities` (`0.3,0,0,0,0,0`), `--speed` (`25.0`), `--open-timeout` (`5.0`) |
| `ws_plan_joint_trajectory_demo` | Planifica una trayectoria a una configuración articular y muestra la validación. | `--positions` (6 valores), `--operation-id`, `--execute` |
| `ws_execute_pending_trajectory_demo` | Confirma una trayectoria por sus identificadores exactos y espera a que termine. | `--operation-id` y `--trajectory-id` obligatorios |
| `ws_cancel_operation_demo` | Planifica una trayectoria y luego la cancela. | `--operation-id` |
| `ws_robot_model_demo` | Descarga el modelo del robot por fragmentos, verifica el SHA-256 y lo guarda. | `--output` (`robot_model.zip`) |

Todos aceptan además:

| Opción | Defecto | Descripción |
| --- | --- | --- |
| `--url` | `ws://127.0.0.1:8765` | URL del backend. |
| `--timeout` | `5.0` | Segundos de espera por conexión y respuesta. En `ws_jog_for_seconds_demo` se llama `--open-timeout`. |

`--operation-id` es opcional: si no se indica, el cliente genera uno único.

## Notas de uso

**Comandos periódicos.** `teleoperation.deadman`, `arm.trajectory_deadman`, `teleoperation.freedrive`,
`arm.joint_jog` y `arm.cartesian_jog` hay que reenviarlos de forma continua. Con
`ws_send_command_demo` un envío aislado no produce movimiento visible: el
watchdog del backend detiene el brazo a los 0,5 s. Para eso están
`ws_jog_for_seconds_demo` y `ws_teleoperation_demo`.

**Planificación y ejecución.** Los objetivos usan planificación articular ROS y
ejecución ROS con aprobación obligatoria. Una pose por nombre usa los datos
articulares guardados. La planificación sola no mueve el robot. El cliente
mantiene `arm.trajectory_deadman` a 10 Hz durante la revision; Enter cancela.
Con `--execute`, hay que escribir `EXECUTE` para confirmar el plan mostrado.
Perder el heartbeat, soltarlo o desconectar al supervisor solicita un aborto
global del gestor. Otra conexion necesita su propio heartbeat antes de confirmar
y asumir la supervision; mantenga ambas conexiones hasta ese momento.

## Approved arm goal examples

Start the production planner, universal interface, execution manager and
controller separately. Named targets also need pose storage. Use known safe
targets in simulation first. Keep the planning client connected during review:

```bash
ros2 run centauro_hmi_ws_examples ws_plan_joint_trajectory_demo \
  --positions '0.2,-1.2,0.4,-1.4,0.0,0.2' --timeout 40
ros2 run centauro_hmi_ws_examples ws_plan_joint_trajectory_demo \
  --positions '0.2,-1.2,0.4,-1.4,0.0,0.2' --timeout 300 --execute
```

The second command offers interactive confirmation; it never auto-confirms on
preview receipt. `ws_send_command_demo` cannot submit/confirm goals: its connection
has no trajectory heartbeat and closes after one command. For named or Cartesian
formats, use the same persistent pattern (target fields are documented in the
[protocol](../teleoperation_hmi_backend/docs/WEBSOCKET_PROTOCOL.md)):

```python
import asyncio
from centauro_hmi_ws_examples.common.client import (
    connect, receive_until, request_ack, require_accepted, trajectory_deadman,
)

async def review():
    async with connect("ws://127.0.0.1:8765", 5) as socket, trajectory_deadman(socket):
        ids = require_accepted(await request_ack(
            socket, "arm.plan_to_named_pose", 5, pose_name="inspection_home"))["result"]
        preview = await receive_until(socket, lambda msg: (
            msg["type"] == "planned_trajectory"
            and msg["payload"]["operation_id"] == ids["operation_id"]
            and msg["payload"]["approvable"]), 40)
        print(preview["payload"])
        answer = await asyncio.to_thread(input, "Type EXECUTE to confirm, anything else cancels: ")
        command = "arm.confirm_plan" if answer == "EXECUTE" else "arm.cancel_plan"
        require_accepted(await request_ack(socket, command, 5, **ids))
        print(await receive_until(socket, lambda msg: (
            msg["type"] == "operation_status"
            and msg["payload"]["operation_id"] == ids["operation_id"]
            and msg["payload"]["final"]), 300))

asyncio.run(review())
```

One approval workflow may be active; finish/cancel it before planning another.
Take `operation_id` and `trajectory_id` from the planning ack/preview and replace
the placeholders below. A preview is confirmable only in
`WAITING_FOR_APPROVAL` with `approvable: true`. If using the separate confirmation
client, leave the original supervisor connected until handover. The confirmation
client maintains its own heartbeat until the terminal result.

```bash
ros2 run centauro_hmi_ws_examples ws_send_command_demo arm.get_planned_trajectory \
  --payload '{"operation_id":"OPERATION_ID","trajectory_id":"TRAJECTORY_ID"}'
ros2 run centauro_hmi_ws_examples ws_execute_pending_trajectory_demo \
  --operation-id OPERATION_ID --trajectory-id TRAJECTORY_ID --timeout 300
ros2 run centauro_hmi_ws_examples ws_send_command_demo operation.cancel \
  --payload '{"operation_id":"OPERATION_ID","trajectory_id":"TRAJECTORY_ID"}'
ros2 run centauro_hmi_ws_examples ws_cancel_operation_demo --timeout 40
```

Manager-wide abort stops its active/queued ROS trajectories, including requests
from other ROS clients, and blocks new dispatches. It is not an emergency stop
and does not stop direct controller submissions or active URScript movements.
Verify the robot stopped before requesting resume:

```bash
ros2 run centauro_hmi_ws_examples ws_send_command_demo arm.abort_execution
ros2 run centauro_hmi_ws_examples ws_send_command_demo arm.resume_execution \
  --payload '{"operator_verified_stop":true}'
```

After resume, start a fresh heartbeat and a new goal/plan/confirmation; heartbeat
recovery never continues the aborted trajectory. Trajectory and teleoperation
deadmen are independent, with the same `command_timeout_sec` (default 0.5 s).
This backend-only watchdog is not safety-rated: process/host failure, executor
starvation or loss of ROS communication requires an independent controller or
hardware watchdog to guarantee stopping.

Single-command examples display the ack; follow broadcasts with your client or
`ros2 topic echo /centauro/hmi/events` to verify final execution/stop outcomes.
The shared receiver retains control events arriving before the ack and allows
large trajectory messages. Never treat an accepted ack as successful motion.

## Ejemplos sueltos

```bash
ros2 run centauro_hmi_ws_examples ws_send_command_demo teleoperation.enable
ros2 run centauro_hmi_ws_examples ws_send_command_demo teleoperation.set_speed --payload '{"percentage":40}'
ros2 run centauro_hmi_ws_examples ws_jog_for_seconds_demo 5 --velocities 0.3,0,0,0,0,0 --speed 25
ros2 run centauro_hmi_ws_examples ws_robot_model_demo --output robot_model.zip
ros2 run centauro_hmi_ws_examples ws_protocol_smoke_test --url ws://192.168.1.50:8765
```

## Escribir tu propio cliente

`centauro_hmi_ws_examples/common/client.py` contiene las utilidades que usan
todos los ejemplos y es el punto de partida más corto para un cliente propio:

- `connect(url, timeout)` — abre la conexión.
- `send_command(socket, name, **payload)` — envía un comando y devuelve su `request_id`.
- `receive_until(socket, predicate, timeout)` — consume mensajes hasta cumplir una condición.
- `request_ack(socket, name, timeout, **payload)` — envía y espera el `ack` correspondiente.
- `require_accepted(ack)` — valida el `ack` y lanza excepción si fue rechazado.
- `trajectory_deadman(socket)` — maintains the separate trajectory heartbeat at
  10 Hz and releases it on exit; use inside the connection context throughout
  planning, review and execution. Sender failures interrupt the workflow.

El contrato completo de mensajes está en
[docs/WEBSOCKET_PROTOCOL.md](../teleoperation_hmi_backend/docs/WEBSOCKET_PROTOCOL.md).
