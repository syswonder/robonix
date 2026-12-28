# Rectangular drawing workspace in machine millimetres.
#
# Paper frame: the drawable rectangle is configured in the deployment's
# config/plotter.yaml (x minimum..maximum, y minimum..maximum, +X right, +Y
# up). Pen-up / pen-down heights also come from config/plotter.yaml.
#
# A call may pass workspace to override only the drawable x/y rectangle.
# All-zero or invalid x/y bounds mean "use the configured workspace".
# z_up/z_down are kept for wire compatibility but ignored: pen heights
# always come from config/plotter.yaml.
float64 x_min
float64 x_max
float64 y_min
float64 y_max
float64 z_up
float64 z_down
