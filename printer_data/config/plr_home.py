# plr_home.py - Home de X/Y midiendo la posicion real previa
#
# PLR_MEASURED_HOME ejecuta G28 X Y y, a partir de los pasos que los
# motores dieron realmente hasta quedar en el final de carrera, calcula
# donde estaba la boquilla ANTES del home:
#
#     x_real_previa = x_final_de_carrera - (pasos_dados * distancia_por_paso)
#
# El resultado no depende de la posicion supuesta (SET_KINEMATIC_POSITION):
# solo del contador de pasos del MCU, que Klipper sincroniza con el MCU al
# terminar cada home. Queda disponible en printer.plr_home:
#     valid, x, y  -> posicion real previa (coordenadas cinematicas)
#     dx, dy       -> real - supuesta (desvio respecto a la posicion guardada)
#
# Instalacion: copiar a ~/klipper/klippy/extras/ y anadir [plr_home] a printer.cfg
# Requiere cinematica cartesiana (stepper_x / stepper_y).


class PLRHome:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.gcode = self.printer.lookup_object('gcode')
        self.status = {'valid': False, 'x': 0., 'y': 0., 'dx': 0., 'dy': 0.}
        self.gcode.register_command(
            'PLR_MEASURED_HOME', self.cmd_PLR_MEASURED_HOME,
            desc="Home de X/Y midiendo la posicion real previa")

    def get_status(self, eventtime):
        return dict(self.status)

    def _xy_steppers(self, kin):
        found = {}
        for s in kin.get_steppers():
            name = s.get_name()
            if name in ('stepper_x', 'stepper_y'):
                found[name[-1]] = s
        if len(found) != 2:
            raise self.gcode.error(
                "plr_home: se requieren stepper_x y stepper_y")
        return found

    def cmd_PLR_MEASURED_HOME(self, gcmd):
        toolhead = self.printer.lookup_object('toolhead')
        steppers = self._xy_steppers(toolhead.get_kinematics())
        self.status = {'valid': False, 'x': 0., 'y': 0., 'dx': 0., 'dy': 0.}
        toolhead.wait_moves()
        before = toolhead.get_position()
        start_steps = dict((a, s.get_mcu_position())
                           for a, s in steppers.items())
        self.gcode.run_script_from_command("G28 X Y")
        toolhead.wait_moves()
        after = toolhead.get_position()
        res = {'valid': True}
        for i, a in enumerate('xy'):
            s = steppers[a]
            moved = (s.get_mcu_position() - start_steps[a]) * s.get_step_dist()
            real = after[i] - moved
            res[a] = real
            res['d' + a] = real - before[i]
        self.status = res
        gcmd.respond_info(
            "PLR: posicion real antes del home X=%.3f Y=%.3f "
            "(desvio respecto a la guardada: dX=%.3f dY=%.3f)"
            % (res['x'], res['y'], res['dx'], res['dy']))


def load_config(config):
    return PLRHome(config)
