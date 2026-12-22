/***************************************************************************
 * Copyright (c) 2024 Microsoft Corporation
 * Copyright (c) 2026-present Eclipse ThreadX contributors
 *
 * This program and the accompanying materials are made available under the
 * terms of the MIT License which is available at
 * https://opensource.org/licenses/MIT.
 *
 * SPDX-License-Identifier: MIT
 **************************************************************************/

/**************************************************************************/
/**************************************************************************/
/**                                                                       */
/** USBX Component                                                        */
/**                                                                       */
/**   DWC2 Controller Driver                                              */
/**                                                                       */
/**************************************************************************/
/**************************************************************************/

#define UX_SOURCE_CODE

/* Include necessary system files.  */

#include "ux_api.h"
#include "ux_dcd_dwc2.h"
#include "ux_device_stack.h"

/**************************************************************************/
/*                                                                        */
/*  FUNCTION                                               RELEASE        */
/*                                                                        */
/*    _ux_dcd_dwc2_endpoint_register_address_get          PORTABLE C      */
/*                                                                        */
/*  DESCRIPTION                                                           */
/*                                                                        */
/*    This function returns the address of the endpoint register          */
/*                                                                        */
/*  INPUT                                                                 */
/*                                                                        */
/*    ed                                    Endpoint descriptor           */
/*                                                                        */
/*  OUTPUT                                                                */
/*                                                                        */
/*    Register address of endpoint.                                       */
/*                                                                        */
/*  CALLS                                                                 */
/*                                                                        */
/*    None                                                                */
/*                                                                        */
/*  CALLED BY                                                             */
/*                                                                        */
/*    DWC2 Controller Driver                                              */
/*                                                                        */
/**************************************************************************/
ULONG  _ux_dcd_dwc2_endpoint_register_address_get(UX_DCD_DWC2_ED *ed)
{

    /* Check for endpoint 0.  */
    if (ed -> ux_dcd_dwc2_ed_index == 0)

        /* Return the address of endpoint 0. */
        return(UX_DCD_DWC2_DOEPCTL);

    else
    {

        /* Check the endpoint direction for the base.  */
        if (ed -> ux_dcd_dwc2_ed_direction  == UX_ENDPOINT_IN)

            /* Endpoint is IN.  */
            return(UX_DCD_DWC2_DIEPCTL + (ed -> ux_dcd_dwc2_ed_index * UX_DCD_DWC2_ENDPOINT_SPACE_SIZE));

        else

            /* Endpoint is OUT.  */
            return(UX_DCD_DWC2_DOEPCTL + (ed -> ux_dcd_dwc2_ed_index * UX_DCD_DWC2_ENDPOINT_SPACE_SIZE));
    }
}
