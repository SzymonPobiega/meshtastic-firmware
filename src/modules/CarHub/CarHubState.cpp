#include "configuration.h"
#ifdef CARHUB
#include "CarHubState.h"

namespace CarHub
{

portMUX_TYPE stateMux = portMUX_INITIALIZER_UNLOCKED;
State state = {};

State snapshot()
{
    portENTER_CRITICAL(&stateMux);
    State copy = state;
    portEXIT_CRITICAL(&stateMux);
    return copy;
}

} // namespace CarHub
#endif
