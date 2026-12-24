"""Browser regression tests for usbx_device_descriptor_generator.html.

Run:  pip install pytest playwright && playwright install chromium
      pytest test/descriptor_generator_regression -v
Set BROWSER_CHANNEL=msedge to use an installed Edge instead of bundled Chromium.
"""
import json
import os
from pathlib import Path

import pytest
from playwright.sync_api import sync_playwright

GENERATOR_DIR = Path(__file__).resolve().parents[2] / "device_descriptor_generator"
PAGE = GENERATOR_DIR / "usbx_device_descriptor_generator.html"
TEMPLATES = sorted((GENERATOR_DIR / "template").glob("usb_device_descriptor_*.json"))


@pytest.fixture(scope="module")
def browser():
    with sync_playwright() as p:
        channel = os.environ.get("BROWSER_CHANNEL") or None
        b = p.chromium.launch(channel=channel)
        yield b
        b.close()


@pytest.fixture()
def page(browser):
    pg = browser.new_page()
    errors = []
    pg.on("pageerror", lambda e: errors.append(str(e)))
    pg.goto(PAGE.as_uri())
    pg.wait_for_load_state("load")
    pg.errors = errors
    yield pg
    pg.close()


def enable(page, cls, count=1):
    page.evaluate(
        """([cls, count]) => {
            const cb = document.getElementById('class-' + cls);
            cb.checked = true;
            toggleUSBClass(cls);
            const n = document.getElementById('class-num-' + cls);
            n.value = count;
            n.dispatchEvent(new Event('change', { bubbles: true }));
        }""",
        [cls, count],
    )


def test_page_loads_without_errors(page):
    assert page.title()
    assert page.errors == []


def test_class_rows_visibility(page):
    visible = page.evaluate(
        "['cdc','dfu','hid','msc','rndis','ecm'].map(c => !document.getElementById('class-' + c).closest('tr').hidden)"
    )
    assert visible == [True, True, True, True, True, True]
    ecm_row = page.locator("#class-ecm").evaluate("(el) => el.closest('tr').innerText")
    assert "CDC ECM - Ethernet Control Model" in ecm_row
    assert page.evaluate("!document.getElementById('class-rndis').closest('tr').hidden")
    assert page.evaluate("document.getElementById('class-printer').closest('tr').hidden")


def test_reorder_note_present(page):
    assert "To reorder classes instances numbers click" in page.content()


def test_dfu_defaults_to_first_position(page):
    enable(page, "hid", 2)
    enable(page, "dfu")
    order = page.evaluate("getInstanceOrder().map(x => x.className + x.instance)")
    assert order == ["dfu1", "hid1", "hid2"]


def test_move_instance_changes_order(page):
    enable(page, "hid", 2)
    enable(page, "dfu")
    first = page.evaluate("getInstanceOrder()[0]")
    page.evaluate("(() => { const o = getInstanceOrder()[1]; moveClassInstance(o.className, o.instance, -1); })()")
    assert page.evaluate("getInstanceOrder()[0]") != first


def test_dfu_interface_string_defaults(page):
    enable(page, "dfu")
    assert page.input_value("#dfu-config-1-dfuIInterface") == "0"
    assert page.input_value("#dfu-config-1-dfuInterfaceString") == "DFU interface"
    assert page.is_disabled("#dfu-config-1-dfuInterfaceString")
    assert page.locator("#dfu-config-1-languageIdDisplay").count() == 1


def test_dfu_descriptors_are_grouped_in_order(page):
    enable(page, "dfu")
    descriptor_titles = [
        title.strip()
        for title in page.locator(
            "#collapseDFUInstance1 > .card-body > .card > .card-header button"
        ).all_text_contents()
    ]
    assert descriptor_titles == ["Interface Descriptor", "Functional Descriptor"]


def test_hid_descriptor_card_title(page):
    enable(page, "hid")
    assert "HID Descriptor" in page.content()


def test_hid_interface_configuration_order(page):
    enable(page, "hid")
    child_order = page.locator("#collapseHIDInterfaceConfig1 > .card-body").evaluate(
        "(el) => [...el.children].map(child => child.id || child.querySelector(':scope > .card-header button')?.innerText.trim() || child.innerText.trim())"
    )
    assert child_order[:4] == [
        "Interface Descriptor",
        "HID Descriptor",
        "Endpoint IN Descriptor",
        "add-endpoint-btn-1",
    ]
    assert page.inner_text("#add-endpoint-btn-1").strip() == "+ add endpoint"
    assert page.locator("#endpoint-out-card-1").is_hidden()


def test_cdc_interface_descriptor_card_and_string(page):
    enable(page, "cdc")
    control_group_titles = [
        title.strip()
        for title in page.locator(
            "#collapseCDCControlConfig1 > .card-body > .card > .card-header button"
        ).all_text_contents()
    ]
    assert control_group_titles == [
        "Control Interface Descriptor",
        "Header Functional Descriptor",
        "Call Management Functional Descriptor",
        "Abstract Control Management Functional Descriptor",
        "Union Functional Descriptor",
        "Notification Endpoint Descriptor",
    ]
    data_group_titles = [
        title.strip()
        for title in page.locator(
            "#collapseCDCDataIf1 > .card-body > .card > .card-header button"
        ).all_text_contents()
    ]
    assert data_group_titles == [
        "Data Interface Descriptor",
        "Data Bulk IN Endpoint Descriptor",
        "Data Bulk OUT Endpoint Descriptor",
    ]
    assert page.locator("#collapseCDCControlConfig1 #cdc-config-fields-1").count() == 1
    assert page.locator("#collapseCDCControlConfig1 #cdc-func-header-fields-1").count() == 1
    assert page.locator("#collapseCDCControlConfig1 #cdc-func-union-fields-1").count() == 1
    assert page.locator("#collapseCDCControlConfig1 #collapseCDCNotify1").count() == 1
    assert page.locator("#collapseCDCDataIf1 #cdc-data-if-fields-1").count() == 1
    assert page.locator("#collapseCDCDataIf1 #collapseCDCBulkIn1").count() == 1
    assert page.locator("#collapseCDCDataIf1 #collapseCDCBulkOut1").count() == 1
    assert page.locator("#cdc-config-fields-1 #cdc-config-1-cdcIInterface").count() == 1
    assert page.locator("#cdc-func-header-fields-1 #cdc-config-1-cdcBcdCDC").count() == 1
    assert page.locator("#cdc-func-call-mgmt-fields-1 #cdc-config-1-cdcDataInterfaceNumber").count() == 1
    assert page.locator("#cdc-func-acm-fields-1 #cdc-config-1-cdcBmCapabilities").count() == 1
    assert page.locator("#cdc-func-union-fields-1").count() == 1
    assert page.locator("#cdc-config-1-languageIdDisplay").count() == 1
    assert page.locator("#cdc-data-if-fields-1 #cdc-config-1-cdcDataIInterface").count() == 1
    assert page.locator("#cdc-config-1-data-languageIdDisplay").count() == 1
    assert "Control Interface Descriptor" in page.content()
    assert page.is_disabled("#cdc-config-1-cdcDataInterfaceString")
    page.fill("#cdc-config-1-cdcDataIInterface", "6")
    page.dispatch_event("#cdc-config-1-cdcDataIInterface", "change")
    assert page.is_enabled("#cdc-config-1-cdcDataInterfaceString")
    page.evaluate("generateDescriptor()")
    outputs = page.evaluate("['c-array','hex','readable','json-array'].map(t => document.getElementById(t + '-output').textContent).join('\\n')")
    assert "CDC ACM data interface" in outputs or "CDC ACM Data string descriptor" in outputs
    page.fill("#cdc-config-1-cdcDataIInterface", "0")
    page.dispatch_event("#cdc-config-1-cdcDataIInterface", "change")
    assert page.input_value("#cdc-config-1-cdcInterfaceString") == "CDC ACM control interface"
    assert page.is_disabled("#cdc-config-1-cdcInterfaceString")

    page.fill("#cdc-config-1-cdcIInterface", "5")
    page.dispatch_event("#cdc-config-1-cdcIInterface", "change")
    assert page.is_enabled("#cdc-config-1-cdcInterfaceString")
    assert page.evaluate("readCDCConfigValues(1).cdcIInterface") == "5"


def test_cdc_ecm_configuration_and_generation(page):
    enable(page, "ecm")
    control_titles = page.evaluate(
        """() => {
            const body = document.querySelector("#collapseECMControlConfig1 > .card-body");
            return Array.from(body.children).flatMap(child => {
                const cards = child.id === "ecm-config-fields-1" ? Array.from(child.children) : [child];
                return cards.map(card => card.querySelector(".card-header button").textContent.trim());
            });
        }"""
    )
    assert control_titles == [
        "Control Interface Descriptor",
        "Header Functional Descriptor",
        "Ethernet Functional Descriptor",
        "Union Functional Descriptor",
        "Notification Endpoint Descriptor",
    ]
    data_titles = page.evaluate(
        """() => Array.from(
            document.querySelector("#collapseECMDataConfig1 > .card-body").children
        ).map(card => card.querySelector(".card-header button").textContent.trim())"""
    )
    assert data_titles == [
        "Data Interface Descriptor",
        "Data Bulk IN Endpoint Descriptor",
        "Data Bulk OUT Endpoint Descriptor",
    ]
    assert page.locator("#collapseECMControlInterface1 #ecm-config-1-ecmIInterface").count() == 1
    assert page.locator("#collapseECMControlInterface1 #ecm-config-1-ecmInterfaceString").count() == 1
    assert page.locator("#collapseECMDataInterface1 #ecm-config-1-ecmDataIInterface").count() == 1
    assert page.locator("#collapseECMDataInterface1 #ecm-config-1-ecmDataInterfaceString").count() == 1
    assert page.locator("#ecm-config-fields-1 #ecm-config-1-ecmBcdCDC").count() == 1
    assert page.locator("#ecm-config-fields-1 #ecm-config-1-ecmMacStringIndex").count() == 1
    assert page.input_value("#ecm-config-1-ecmIInterface") == "0"
    assert page.input_value("#ecm-config-1-ecmInterfaceString") == "CDC ECM control interface"
    assert page.locator("#ecm-config-1-languageIdDisplay").input_value() == "0x0409"
    assert page.is_disabled("#ecm-config-1-ecmInterfaceString")
    page.fill("#ecm-config-1-ecmIInterface", "5")
    page.dispatch_event("#ecm-config-1-ecmIInterface", "change")
    assert page.is_enabled("#ecm-config-1-ecmInterfaceString")
    assert page.is_enabled("#ecm-config-1-languageIdDisplay")
    assert page.input_value("#ecm-config-1-ecmDataIInterface") == "0"
    assert page.input_value("#ecm-config-1-ecmDataInterfaceString") == "CDC ECM data interface"
    assert page.locator("#ecm-config-1-data-languageIdDisplay").input_value() == "0x0409"
    assert page.is_disabled("#ecm-config-1-ecmDataInterfaceString")
    page.fill("#ecm-config-1-ecmDataIInterface", "6")
    page.dispatch_event("#ecm-config-1-ecmDataIInterface", "change")
    assert page.is_enabled("#ecm-config-1-ecmDataInterfaceString")
    assert page.is_enabled("#ecm-config-1-data-languageIdDisplay")

    page.evaluate("generateDescriptor()")
    generated = json.loads(page.inner_text("#json-array-output"))
    assert generated["classes"]["ecm"]["instances"][0]["interfaceConfig"]["ecmMacStringIndex"] == 4
    assert generated["classes"]["ecm"]["instances"][0]["interfaceConfig"]["ecmIInterface"] == 5
    assert generated["classes"]["ecm"]["instances"][0]["interfaceConfig"]["ecmInterfaceString"] == "CDC ECM control interface"
    assert generated["classes"]["ecm"]["instances"][0]["interfaceConfig"]["ecmDataIInterface"] == 6
    assert generated["classes"]["ecm"]["instances"][0]["interfaceConfig"]["ecmDataInterfaceString"] == "CDC ECM data interface"
    assert "CDC ECM" in page.inner_text("#readable-output")
    outputs = page.evaluate("['c-array','hex','readable','json-array'].map(t => document.getElementById(t + '-output').textContent).join('\\n')")
    assert "CDC ECM control interface" in outputs
    assert "CDC ECM data interface" in outputs
    assert page.errors == []


def test_cdc_rndis_configuration_and_generation(page):
    enable(page, "rndis")
    control_titles = page.evaluate(
        """() => {
            const body = document.querySelector("#collapseRNDISControlConfig1 > .card-body");
            return Array.from(body.children).flatMap(child => {
                const cards = child.id === "rndis-config-fields-1" ? Array.from(child.children) : [child];
                return cards.map(card => card.querySelector(".card-header button").textContent.trim());
            });
        }"""
    )
    assert control_titles == [
        "Control Interface Descriptor",
        "Header Functional Descriptor",
        "Call Management Functional Descriptor",
        "Abstract Control Management Functional Descriptor",
        "Union Functional Descriptor",
        "Notification Endpoint Descriptor",
    ]
    data_titles = page.evaluate(
        """() => Array.from(
            document.querySelector("#collapseRNDISDataConfig1 > .card-body").children
        ).map(card => card.querySelector(".card-header button").textContent.trim())"""
    )
    assert data_titles == [
        "Data Interface Descriptor",
        "Data Bulk IN Endpoint Descriptor",
        "Data Bulk OUT Endpoint Descriptor",
    ]
    assert page.locator("#collapseRNDISControlInterface1 #rndis-config-1-rndisIInterface").count() == 1
    assert page.locator("#collapseRNDISDataInterface1 #rndis-config-1-rndisDataIInterface").count() == 1
    assert page.input_value("#rndis-config-1-rndisIInterface") == "0"
    assert page.input_value("#rndis-config-1-rndisInterfaceString") == "CDC RNDIS control interface"
    assert page.locator("#rndis-config-1-languageIdDisplay").input_value() == "0x0409"
    assert page.is_disabled("#rndis-config-1-rndisInterfaceString")
    assert page.input_value("#rndis-config-1-rndisDataIInterface") == "0"
    assert page.input_value("#rndis-config-1-rndisDataInterfaceString") == "CDC RNDIS data interface"
    assert page.locator("#rndis-config-1-data-languageIdDisplay").input_value() == "0x0409"
    assert page.is_disabled("#rndis-config-1-rndisDataInterfaceString")
    page.fill("#rndis-config-1-rndisIInterface", "5")
    page.dispatch_event("#rndis-config-1-rndisIInterface", "change")
    page.fill("#rndis-config-1-rndisDataIInterface", "6")
    page.dispatch_event("#rndis-config-1-rndisDataIInterface", "change")
    assert page.is_enabled("#rndis-config-1-rndisInterfaceString")
    assert page.is_enabled("#rndis-config-1-languageIdDisplay")
    assert page.is_enabled("#rndis-config-1-rndisDataInterfaceString")
    assert page.is_enabled("#rndis-config-1-data-languageIdDisplay")

    page.evaluate("generateDescriptor()")
    generated = json.loads(page.inner_text("#json-array-output"))
    assert "rndis" in generated["classes"]
    interface_config = generated["classes"]["rndis"]["instances"][0]["interfaceConfig"]
    assert interface_config["rndisIInterface"] == 5
    assert interface_config["rndisInterfaceString"] == "CDC RNDIS control interface"
    assert interface_config["rndisDataIInterface"] == 6
    assert interface_config["rndisDataInterfaceString"] == "CDC RNDIS data interface"
    outputs = page.evaluate("['c-array','hex','readable','json-array'].map(t => document.getElementById(t + '-output').textContent).join('\\n')")
    assert "CDC RNDIS control interface" in outputs
    assert "CDC RNDIS data interface" in outputs
    assert page.errors == []


@pytest.mark.parametrize("template", TEMPLATES, ids=lambda p: p.name)
def test_template_json_round_trip(page, template):
    """Load a template through the page's Load JSON flow and save it back unchanged."""
    assert TEMPLATES, "no template JSON files found"

    with page.expect_file_chooser() as chooser:
        page.evaluate("loadJSON()")
    chooser.value.set_files(str(template))
    page.wait_for_function(
        "() => document.getElementById('class-hid').checked || document.querySelector('[id^=class-]:checked')"
    )
    page.wait_for_timeout(500)

    with page.expect_download() as download:
        page.evaluate("saveJSON()")
    saved = json.loads(Path(download.value.path()).read_text(encoding="utf-8"))
    expected = json.loads(template.read_text(encoding="utf-8"))

    assert page.errors == []
    assert saved == expected

def test_json_code_tab_shows_json(page):
    enable(page, "dfu")
    page.click("text=JSON Code")
    assert page.is_visible("#json-array-output")
    assert page.inner_text("#json-array-output") == "// Click Generate to create USB Device Descriptor"
    page.evaluate("generateDescriptor()")
    shown = json.loads(page.inner_text("#json-array-output"))
    assert "dfu" in shown["classes"]


@pytest.mark.parametrize(
    "tab,output_id,filename",
    [
        ("c-array", "c-array-output", "ux_device_descriptor.c"),
        ("json-array", "json-array-output", "ux_device_descriptor.json"),
        ("hex", "hex-output", "ux_device_descriptor_hex.txt"),
        ("readable", "readable-output", "ux_device_descriptor_readable.txt"),
    ],
)
def test_save_buttons_use_expected_filenames(page, tab, output_id, filename):
    enable(page, "dfu")
    page.evaluate("generateDescriptor()")
    page.evaluate(f"switchTab('{tab}', document.querySelector('.tab-button'))")
    with page.expect_download() as download:
        page.click(f"#{tab} .output-actions button:has-text('Save')")
    assert download.value.suggested_filename == filename
    saved = Path(download.value.path()).read_text(encoding="utf-8")
    assert saved == page.inner_text(f"#{output_id}")


def test_default_and_reset_output_comment(page):
    msg = "// Click Generate to create USB Device Descriptor"
    ids = ["c-array-output", "json-array-output", "hex-output", "readable-output"]
    assert [page.inner_text(f"#{i}") for i in ids] == [msg] * 4
    page.evaluate("generateDescriptor()")
    assert page.inner_text("#c-array-output") != msg
    page.evaluate("resetForm()")
    assert [page.inner_text(f"#{i}") for i in ids] == [msg] * 4


def test_class_defines_in_c_code(page):
    enable(page, "hid", 2)
    enable(page, "dfu")
    enable(page, "cdc")
    page.evaluate("generateDescriptor()")
    text = page.inner_text("#c-array-output")
    defines = {}
    for line in text.splitlines():
        parts = line.split()
        if len(parts) == 3 and parts[0] == "#define" and parts[1].startswith("UX_DEVICE_"):
            defines[parts[1]] = int(parts[2])
    assert defines == {
        "UX_DEVICE_DFU_CFG": 0,
        "UX_DEVICE_DFU_ITF": 0,
        "UX_DEVICE_HID_1_CFG": 0,
        "UX_DEVICE_HID_1_ITF": 1,
        "UX_DEVICE_HID_2_CFG": 0,
        "UX_DEVICE_HID_2_ITF": 2,
        "UX_DEVICE_CDC_ACM_CFG": 0,
        "UX_DEVICE_CDC_ACM_ITF": 3,
    }


def test_class_defines_follow_language_id_array(page):
    enable(page, "dfu")
    page.evaluate("generateDescriptor()")
    text = page.inner_text("#c-array-output")
    assert text.index("device_framework_language_id") < text.index("UX_DEVICE_DFU_CFG")


def test_hid_add_out_endpoint(page):
    enable(page, "hid")
    out = page.evaluate(
        """() => {
            document.getElementById('interface-1-bInterfaceProtocol').value = '0x00';
            document.getElementById('interface-1-bInterfaceProtocol').dispatchEvent(new Event('change', { bubbles: true }));
            addOptionalEndpoint(1);
            return [
                document.getElementById('endpoint-out-card-1').style.display,
                document.getElementById('endpoint-out-1-endpointBEndpointAddress').value,
                document.getElementById('endpoint-1-endpointBEndpointAddress').value
            ];
        }"""
    )
    assert out[0] == "block"
    assert out[1] != out[2]
    assert page.errors == []


def _endpoint_values(page):
    return page.evaluate("() => getEndpointAddressElements().map(e => [e.id, e.value])")


def test_endpoint_addresses_auto_assigned_across_classes(page):
    enable(page, "msc")
    enable(page, "cdc")
    page.evaluate("generateDescriptor()")
    vals = _endpoint_values(page)
    fs = [v for i, v in vals if "-hs-" not in i and not i.endswith("HS")]
    assert len(fs) == len(set(fs)), vals
    assert sorted(set(v for _, v in vals)) == sorted(set(fs))


def test_endpoint_manual_edit_preserved_when_adding_class(page):
    enable(page, "msc")
    page.evaluate(
        """() => {
            const el = getEndpointAddressElements()[0];
            el.value = '0x85';
            el.dispatchEvent(new Event('change', { bubbles: true }));
        }"""
    )
    first = _endpoint_values(page)[0]
    enable(page, "cdc")
    page.evaluate("generateDescriptor()")
    vals = dict(_endpoint_values(page))
    assert vals[first[0]] == "0x85"
    assert list(vals.values()).count("0x85") == 2  # FS + HS of the same endpoint


def test_msc_interface_string(page):
    enable(page, "msc")
    assert page.input_value("#msc-config-1-mscIInterface") == "0"
    assert page.is_disabled("#msc-config-1-mscInterfaceString")
    assert page.is_visible("#msc-config-1-languageIdDisplay") or page.is_disabled("#msc-config-1-languageIdDisplay")
    page.evaluate("document.getElementById('collapseMSCInstance1').classList.add('show')")
    page.fill("#msc-config-1-mscIInterface", "4")
    page.dispatch_event("#msc-config-1-mscIInterface", "change")
    assert page.is_enabled("#msc-config-1-mscInterfaceString")
    page.fill("#msc-config-1-mscInterfaceString", "My MSC")
    page.evaluate("generateDescriptor()")
    hexs = page.inner_text("#hex-output")
    assert "04" in hexs
    assert page.evaluate("readMassStorageConfigValues(1).mscIInterface") == 4
    assert page.errors == []


def test_msc_interface_configuration_order(page):
    enable(page, "msc")
    descriptor_titles = [
        title.strip()
        for title in page.locator(
            "#collapseMSCInterfaceConfig1 > .card-body > .card > .card-header button"
        ).all_text_contents()
    ]
    assert descriptor_titles == [
        "Interface Descriptor",
        "Bulk IN Endpoint Descriptor",
        "Bulk OUT Endpoint Descriptor",
    ]
