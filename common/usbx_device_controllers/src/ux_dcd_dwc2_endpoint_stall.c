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
/*  FUNCTION                                                 RELEASE      */
/*                                                                        */
/*    _ux_dcd_dwc2_endpoint_stall                           PORTABLE C    */
/*                                                           6.0          */
/*                                                                        */
/*  DESCRIPTION                                                           */
/*                                                                        */
/*    This function will stall a physical endpoint.                       */
/*                                                                        */
/*  INPUT                                                                 */
/*                                                                        */
/*    dcd_dwc2                              Pointer to device controller  */
/*    endpoint                              Pointer to endpoint container */
/*                                                                        */
/*  OUTPUT                                                                */
/*                                                                        */
/*    Completion Status                                                   */
/*                                                                        */
/*  CALLS                                                                 */
/*                                                                        */
/*    _ux_dcd_dwc2_register_write            Write register               */
/*    _ux_dcd_dwc2_register_read             Read register                */
/*                                                                        */
/*  CALLED BY                                                             */
/*                                                                        */
/*    DWC2 Controller Driver                                              */
/*                                                                        */
/**************************************************************************/
UINT  _ux_dcd_dwc2_endpoint_stall(UX_DCD_DWC2 *dcd_dwc2, UX_SLAVE_ENDPOINT *endpoint)
{

UX_DCD_DWC2_ED     *ed;
ULONG               endpoint_register;
ULONG               endpoint_address;

    /* Get the physical endpoint address in the endpoint container.  */
    ed =  (UX_DCD_DWC2_ED *) endpoint -> ux_slave_endpoint_ed;

    /* Check the endpoint direction for the base.  */
    if (ed -> ux_dcd_dwc2_ed_direction  == UX_ENDPOINT_IN)

        /* Endpoint is IN.  */
        endpoint_address = (UX_DCD_DWC2_DIEPCTL + (ed -> ux_dcd_dwc2_ed_index * UX_DCD_DWC2_ENDPOINT_SPACE_SIZE));

    else

        /* Endpoint is OUT.  */
        endpoint_address = (UX_DCD_DWC2_DOEPCTL + (ed -> ux_dcd_dwc2_ed_index * UX_DCD_DWC2_ENDPOINT_SPACE_SIZE));

    /* Read the current EP register.  */
       endpoint_register =  _ux_dcd_dwc2_register_read(dcd_dwc2, endpoint_address);

    /* Check the direction. Is the endpoint IN ? */
    if (ed -> ux_dcd_dwc2_ed_direction == UX_ENDPOINT_IN)
    {

        /* Check if the endpoint is enabled.  */
        if (endpoint_register & UX_DCD_DWC2_DIEPCTL_EPENA)

            /* Disabled the endpoint.  */
            endpoint_register |= UX_DCD_DWC2_DIEPCTL_EPDIS;

    }

    /* Set the stall bit.  */
    endpoint_register |= UX_DCD_DWC2_DIEPCTL_STALL;

    /* Write the endpoint register.  */
    _ux_dcd_dwc2_register_write(dcd_dwc2, endpoint_address, endpoint_register);

    /* Set the endpoint to stall.  */
    ed -> ux_dcd_dwc2_ed_status |=  UX_DCD_DWC2_ED_STATUS_STALLED;

    /* This function never fails.  */
    return(UX_SUCCESS);
}
